/*
 * This file is part of the libopeninv project.
 *
 * Copyright (C) 2011 Johannes Huebner <dev@johanneshuebner.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <libopencm3/stm32/flash.h>
#include <libopencm3/stm32/iwdg.h>
#include <libopencm3/stm32/desig.h>
#include <libopencm3/stm32/crc.h>
#include "params.h"
#include "param_save.h"
#include "hwdefs.h"
#include "my_string.h"

#define NUM_PARAMS ((PARAM_BLKSIZE - 8) / sizeof(PARAM_ENTRY))
#define PARAM_WORDS (PARAM_BLKSIZE / 4)

typedef struct
{
   uint16_t key;
   uint8_t dummy;
   uint8_t flags;
   uint32_t value;
} PARAM_ENTRY;

typedef struct
{
   PARAM_ENTRY data[NUM_PARAMS];
   uint32_t crc;
   uint32_t padding;
} PARAM_PAGE;

static uint32_t GetFlashAddress()
{
   uint32_t flashSize = desig_get_flash_size();

   //Always save parameters to last flash page
   return FLASH_BASE + flashSize * 1024 - PARAM_BLKNUM * PARAM_BLKSIZE;
}

/**
* Save parameters to flash
*
* @return CRC of parameter flash page
*/
/**
* Build one word of the parameter page.
*
* The page is a PARAM_ENTRY array: {uint16 key; uint8 dummy; uint8 flags;
* uint32 value}, so two little endian words per entry. Everything that is not
* a stored parameter stays erased, as memset32() to 0xFFFFFFFF used to leave
* it, and `dummy` keeps its erased 0xFF.
*/
static uint32_t parm_page_word(uint32_t idx)
{
   uint32_t param = idx >> 1;

   if (param >= NUM_PARAMS || param >= Param::PARAM_LAST)
      return 0xFFFFFFFF;

   if (Param::GetType((Param::PARAM_NUM)param) != Param::TYPE_PARAM)
      return 0xFFFFFFFF;

   if (idx & 1)
      return (uint32_t)Param::Get((Param::PARAM_NUM)param);

   const Param::Attributes *pAtr = Param::GetAttrib((Param::PARAM_NUM)param);
   uint32_t flags = (uint32_t)Param::GetFlag((Param::PARAM_NUM)param);

   return ((uint32_t)pAtr->id & 0xFFFF)   /* key   */
          | (0xFFu << 16)                 /* dummy, left erased */
          | ((flags & 0xFF) << 24);       /* flags */
}

uint32_t parm_save()
{
   uint32_t idx;
   uint32_t paramAddress = GetFlashAddress();
   uint32_t check = 0xFFFFFFFF;
   uint32_t* baseAddress = (uint32_t*)paramAddress;
   uint32_t crc = 0;

   for (int i = 0; i < PARAM_WORDS; i++, baseAddress++)
      check &= *baseAddress;

   crc_reset();
   flash_unlock();

   /* Feed the watchdog across the flash work.
    *
    * The save handlers call this with interrupts disabled, to keep the CRC
    * unit to themselves, so the periodic task that normally kicks the IWDG
    * cannot run. A page erase takes up to 40 ms and a full page is 512 word
    * programs, which together outlast a short watchdog period. iwdg_reset()
    * is a single register write and is safe with interrupts off.
    */
   iwdg_reset();

   if (check != 0xFFFFFFFF)
      flash_erase_page(paramAddress);

   iwdg_reset();

   /* The page is streamed a word at a time rather than built in RAM first.
    *
    * This used to assemble the whole 2 KB page in a PARAM_PAGE local and then
    * copy it to flash. On a 20 KB part whose application already needs about
    * 16 KB -- and whose stack top the bootloader pins at 0x20005000, since it
    * enters the application with a plain call and never reloads MSP -- a 2 KB
    * frame does not fit. It overlapped RAM that the ADC's DMA channel writes,
    * and DMA is not stopped by cm_disable_interrupts(), so the buffer changed
    * underneath the programming loop: about 29 of 512 words reached flash with
    * stale contents. The giveaway was a word that held 218 in RAM and 219 in
    * flash, which programming cannot produce, since it only clears bits. The
    * stored CRC therefore never matched and parm_load() fell back to built-in
    * defaults at every boot, silently losing the whole configuration.
    *
    * Generating each word on demand needs no buffer at all, so there is
    * nothing for DMA to corrupt and nothing on the stack to overflow. The CRC
    * is accumulated over the same words, in the same order, that
    * crc_calculate_block() covered before, so the page format is unchanged and
    * parm_load() reads old and new pages alike.
    *
    * Diagnosed on a ZombieVerter bench 2026-12-22.
    */
   for (idx = 0; idx < 2 * NUM_PARAMS; idx++)
   {
      uint32_t word = parm_page_word(idx);

      crc = crc_calculate(word);
      flash_program_word(paramAddress + idx * sizeof(uint32_t), word);

      if ((idx & 0x3F) == 0) //every 64 words
         iwdg_reset();
   }

   /* CRC word, then the padding word, both outside the CRC itself. */
   flash_program_word(paramAddress + (2 * NUM_PARAMS) * sizeof(uint32_t), crc);
   flash_program_word(paramAddress + (2 * NUM_PARAMS + 1) * sizeof(uint32_t),
                      0xFFFFFFFF);

   iwdg_reset();
   flash_lock();
   return crc;
}

/**
* Load parameters from flash
*
* @retval 0 Parameters loaded successfully
* @retval -1 CRC error, parameters not loaded
*/
int parm_load()
{
   uint32_t paramAddress = GetFlashAddress();
   PARAM_PAGE *parmPage = (PARAM_PAGE *)paramAddress;

   crc_reset();
   uint32_t crc = crc_calculate_block(((uint32_t*)parmPage), (2 * NUM_PARAMS));

   if (crc == parmPage->crc)
   {
      for (unsigned int idxPage = 0; idxPage < NUM_PARAMS; idxPage++)
      {
         Param::PARAM_NUM idx = Param::NumFromId(parmPage->data[idxPage].key);
         if (idx != Param::PARAM_INVALID && Param::GetType((Param::PARAM_NUM)idx) == Param::TYPE_PARAM)
         {
            Param::SetFixed(idx, parmPage->data[idxPage].value);
            Param::SetFlagsRaw(idx, parmPage->data[idxPage].flags);
         }
      }
      return 0;
   }

   return -1;
}
