/*
 * This file is part of the stm32-... project.
 *
 * Copyright (C) 2025 Johannes Huebner <dev@johanneshuebner.com>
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
#include <libopencm3/stm32/desig.h>
#include <libopencm3/cm3/scb.h>
#include "sdocommands.h"
#include "param_save.h"

//Some functions use the "register" keyword which C++ doesn't like
//We can safely ignore that as we don't even use those functions
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wregister"
#include <libopencm3/cm3/cortex.h>
#pragma GCC diagnostic pop

#define SDO_INDEX_SERIAL      0x5000
#define SDO_INDEX_STRINGS     0x5001
#define SDO_CMD_SAVE          0
#define SDO_CMD_LOAD          1
#define SDO_CMD_RESET         2
#define SDO_CMD_DEFAULTS      3
#define SDO_CMD_START         4
#define SDO_CMD_STOP          5
#define SDO_CMD_CLEAR_CAN     6

bool SdoCommands::saveEnabled = true;
CanMap* SdoCommands::canMap;

void SdoCommands::ProcessStandardCommands(CanSdo::SdoFrame* sdoFrame)
{
   if (sdoFrame->index == SDO_INDEX_SERIAL && sdoFrame->cmd == SDO_READ)
   {
      sdoFrame->cmd = SDO_READ_REPLY;
      switch (sdoFrame->subIndex)
      {
      case 0:
         sdoFrame->data = DESIG_UNIQUE_ID0;
         break;
      case 1:
         sdoFrame->data = DESIG_UNIQUE_ID1;
         break;
      case 2:
         sdoFrame->data = DESIG_UNIQUE_ID2;
         break;
      case 3:
         sdoFrame->data = Param::GetIdSum();
         break;
      default:
         sdoFrame->cmd = SDO_ABORT;
         sdoFrame->data = SDO_ERR_INVIDX;
      }
   }
   else if (sdoFrame->index == SDO_INDEX_COMMANDS && sdoFrame->cmd == SDO_WRITE)
   {
      sdoFrame->cmd = SDO_WRITE_REPLY;

      switch (sdoFrame->subIndex)
      {
      case SDO_CMD_SAVE:
         if (saveEnabled)
         {
            /* Parameters first, CAN map second.
             *
             * Both write flash with interrupts disabled. While the map went
             * first, anything that reset the board part way through -- a hung
             * map walk, a watchdog -- landed after the parameter page had been
             * erased and before it was rewritten, so a failed save did not
             * merely fail: it discarded every stored setting. Saving the
             * parameters first means the worst such a failure costs is the CAN
             * map, which is rebuilt from the parameters anyway.
             *
             * Caveat for projects that put both in ONE flash page, which
             * de5b53a made possible: both writers check and erase the whole
             * page, so whichever runs second erases what the first wrote, and
             * the note on that commit says the module writing the start of the
             * page must go first. This swap therefore only holds where the two
             * live on separate pages, as PARAM_BLKNUM != CAN1_BLKNUM gives. If
             * they share a page, order it by which one owns the start instead.
             */
            cm_disable_interrupts();
            parm_save();
            if (0 != canMap) canMap->Save();
            cm_enable_interrupts();
         }
         else
         {
            sdoFrame->cmd = SDO_ABORT;
            sdoFrame->data = SDO_ERR_GENERAL;
         }
         break;
      case SDO_CMD_LOAD:
         //We disable interrupts to prevent concurrent access of the CRC unit
         cm_disable_interrupts();
         parm_load();
         cm_enable_interrupts();
         Param::Change(Param::PARAM_LAST);
         break;
      case SDO_CMD_RESET:
         scb_reset_system();
         break;
      case SDO_CMD_DEFAULTS:
         Param::LoadDefaults();
         Param::Change(Param::PARAM_LAST);
         break;
      case SDO_CMD_CLEAR_CAN:
         if (0 != canMap) canMap->Clear();
         break;
      default:
         sdoFrame->cmd = SDO_ABORT;
         sdoFrame->data = SDO_ERR_INVIDX;
      }
   }
   else
   {
      sdoFrame->cmd = SDO_ABORT;
      sdoFrame->data = SDO_ERR_INVIDX;
   }
}
