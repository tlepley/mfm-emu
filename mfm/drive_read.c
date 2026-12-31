// This module is routines for reading the disk drive.
// drive_setup sets up the drive for reading.
// drive_read_disk reads the disk drive.
// drive_seek_test tests the head positioning.
// drive_read_track read a track of deltas from a drive. It steps the
//    head if necessary.
// 
// The drive must be at track 0 on startup or drive_seek_track0 called.
//
// 01/13/25 DJG Fixes for xebec_skew processing. Skew not same on all tracks.
// 06/02/2023 DJG Fixed write fault error reading NEC drive
// 07/05/2019 DJG Added support for using recovery signal
// 03/09/2018 DJG Added logic to not retry when requested to read more
//   cylinders or heads than analyze determined
// 11/05/2016 DJG Made retry seek progression more like it was before change below
// 10/16/2016 DJG Added control over seek on retry
// 10/02/2016 DJG Rob Jarratt change to clean up confusing code.
//
// Copyright 2023 David Gesswein.
// This file is part of MFM disk utilities.
//
// MFM disk utilities is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// MFM disk utilities is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with MFM disk utilities.  If not, see <http://www.gnu.org/licenses/>.
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <math.h>
#include <inttypes.h>
#include <time.h>

#include <prussdrv.h>
#include <pruss_intc_mapping.h>

#include "msg.h"
#include "crc_ecc.h"
#include "emu_tran_file.h"
#include "mfm_decoder.h"
#include "cmd.h"
#include "cmd_write.h"
#include "deltas_read.h"
#include "pru_setup.h"
#include "drive.h"
#include "board.h"

static int map_logical_to_physical_head(DRIVE_PARAMS *drive_params, int head) {
   if (!drive_params->head_map_specified) {
      return head;
   }
   for (int i = 0; i < MAX_HEAD; i++) {
      if (drive_params->head_map[i] == head) {
         return i;
      }
   }
   return head;
}

// Read the disk.
//  drive params specifies the information needed to decode the drive and what
//    files should be written from the data read
//
// drive_params: Drive parameters
// deltas: Memory array containing the raw MFM delta time transition data
void drive_read_disk(DRIVE_PARAMS *drive_params, void *deltas, int max_deltas)
{
   // Loop variable
   int cyl, head;
   int cntr;
   // Heads to read in each pass over the cylinders, normally all in one pass
   int pass_heads = drive_params->num_head;
   int num_pass, pass_cyl, first_head;
   // Retry counter, counts up
   int err_cnt;
   // No seek retry counter, counts down
   int no_seek_count;
   // Read status
   SECTOR_DECODE_STATUS sector_status = 0;
   // The status of each sector
   SECTOR_STATUS sector_status_list[MAX_SECTORS];
   // We use this to summarize the list above has any errors
   int sect_err;
   // For retry we do various length seeks. This is the maximum length we will do
   int seek_len;
   // Cylinder difference when a seek error occurs
   int seek_difference;

   // Timing stuff for testing
#ifdef CLOCK_MONOTONIC_RAW
#define CLOCK CLOCK_MONOTONIC_RAW
#else
#define CLOCK CLOCK_MONOTONIC
#endif
   struct timespec tv_start;
   double start, last = 0;
   double min = 9e9, max = 0, tot = 0;
   int count = 0;
   int recovery_active = 0;

   // Start up delta reader
   deltas_start_thread(drive_params);

   mfm_decode_setup(drive_params, 1);

   if (drive_params->heads_per_pass > 0 &&
         drive_params->heads_per_pass < pass_heads) {
      pass_heads = drive_params->heads_per_pass;
   }
   num_pass = pass_heads > 0 ?
         (drive_params->num_head + pass_heads - 1) / pass_heads : 0;

   for (pass_cyl = 0; pass_cyl < num_pass * drive_params->num_cyl; pass_cyl++) {
      cyl = pass_cyl % drive_params->num_cyl;
      first_head = pass_cyl / drive_params->num_cyl * pass_heads;
      if (cyl == 0 && num_pass > 1)
         msg(MSG_INFO, "Reading from head %d\n", first_head);
      if (cyl % 5 == 0)
         msg(MSG_PROGRESS, "At cyl %d\r", cyl);
      for (head = first_head; head < first_head + pass_heads &&
            head < drive_params->num_head; head++) {
         int recovered = 0;
         int retries;

         err_cnt = 0;
         no_seek_count = drive_params->no_seek_retries;
         seek_len = 1;
         // Clear sector status here so we can see if different sectors
         // successfully read on different reads.
         mfm_init_sector_status_list(sector_status_list, drive_params->num_sectors);
         if (cyl >= drive_params->noretry_cyl || 
             head >= drive_params->noretry_head) {
            retries = 0;
         } else {
            retries = drive_params->retries;
         }
         do {
            // First error retry without seek, second with third without etc
            // Hopefully by moving head it will settle slightly differently
            // allowing data to be read
            if (no_seek_count <= 0) {
               int clip_seek_len = seek_len;

               // In recovery mode the drive will perform a microstep instead
               // of a full cylinder step. The sequency of microsteps positions
               // will repeat after a drive dependent number of steps
               if (drive_params->recovery) {
                  if (!recovery_active) {
                     drive_enable_recovery(1);
                     recovery_active = 1;
                  }
                  drive_step(drive_params->step_speed, 1, 
                     DRIVE_STEP_NO_UPDATE_CYL, DRIVE_STEP_FATAL_ERR);
               } else {
                  if (cyl + seek_len >= drive_params->num_cyl) {
                     clip_seek_len = drive_params->num_cyl - cyl - 1;
                  }
                  if (cyl + seek_len < 0) {
                     clip_seek_len = -cyl;
                  }
                  //printf("seeking %d %d %d\n",err_cnt, seek_len, seek_len + cyl);
                  if (clip_seek_len != 0) {
                     drive_step(drive_params->step_speed, clip_seek_len, 
                        DRIVE_STEP_UPDATE_CYL, DRIVE_STEP_FATAL_ERR);
                     drive_step(drive_params->step_speed, -clip_seek_len, 
                        DRIVE_STEP_UPDATE_CYL, DRIVE_STEP_FATAL_ERR);
                  }
                  if (seek_len < 0) {
                     seek_len = seek_len * 2;
                     if (seek_len <= -drive_params->num_cyl) {
                        seek_len = -1;
                     }
                  }
                  seek_len = -seek_len;
                  if (seek_len == 0) {
                     seek_len = 1;
                  }
               }
               no_seek_count = drive_params->no_seek_retries;
            }
            no_seek_count--;
            clock_gettime(CLOCK, &tv_start);
            start = tv_start.tv_sec + tv_start.tv_nsec / 1e9;
            if (last != 0) {
#if 0
               if (start-last > 40e-3)
                  printf("gettime delta ms %f\n", (start-last) * 1e3);
#endif
               if (start-last > max)
                  max = start-last;
               if (start-last < min)
                  min = start-last;
               tot += start-last;
               count++;
            }
            last = start;

            drive_read_track(drive_params, cyl, head, deltas, max_deltas, 0);

            sector_status = mfm_decode_track(drive_params, cyl, head,
               deltas, &seek_difference, sector_status_list);

            // See if sector list shows any with errors. The sector list
            // contains the information on the best read for each sector so
            // even if the last read had errors we may have recovered all the
            // data without errors.
            sect_err = 0;
            for (cntr = 0; cntr < drive_params->num_sectors; cntr++) {
               if (UNRECOVERED_ERROR(sector_status_list[cntr].status)) {
                  sect_err = 1;
               }
            }
            // Looks like a seek error. Sector headers which don't have the
            // expected cylinder such as when tracks are spared can trigger
            // this also
            if (sector_status & SECT_WRONG_CYL) {
               if (err_cnt < retries) {
                  msg(MSG_ERR, "Retrying seek cyl %d, cyl off by %d\n", cyl,
                        seek_difference);
                  drive_step(drive_params->step_speed, seek_difference, 
                     DRIVE_STEP_NO_UPDATE_CYL, DRIVE_STEP_FATAL_ERR);
               }
            }

            if (UNRECOVERED_ERROR(sector_status) && !sect_err) {
               recovered = 1;
            }
         // repeat until we get all the data or run out of retries
         } while (sect_err && err_cnt++ < retries);
         if (recovery_active) {
           drive_enable_recovery(0);
           // My ST225 doesn't follow the manual behavior of inactivating seek
           // complete after recovery goes inactive while it repositions the 
           // heads. The heads seem to be moving since I get data from several
           // cylinders. If a step is done the drive gets confused and needs 
           // to be power cylcled. This delay seems to make it work.
           usleep(25000);
           // Wait for seek complete 
           if (pru_exec_cmd(CMD_CHECK_READY, 0)) {
              drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
              exit(1);
           }
           recovery_active = 0;
         }
         if (err_cnt > 0) {
            if (err_cnt == retries + 1) {
               msg(MSG_ERR, "Retries failed cyl %d head %d\n", cyl, head);
            } else {
               msg(MSG_INFO, "All sectors recovered %safter %d retries cyl %d head %d\n",
                     recovered ? "from multiple reads " : "", err_cnt, cyl, head);
            }
         }
         mfm_end_track(drive_params, cyl, head);
      }
   }

   mfm_decode_done(drive_params);

   printf("Track read time in ms min %f max %f avg %f\n", min * 1e3, 
         max * 1e3, tot * 1e3 / count);

   deltas_stop_thread();

   return;
}

// Check the heads are on the expected cylinder using the sector headers
//
// drive_params: Drive parameters
// cyl: Cylinder the heads should be on
// deltas: Memory array containing the raw MFM delta time transition data
// max_deltas: Size of deltas array
// return: Cylinder found, cyl if any header has it. -1 if no header readable
static int seek_test_read_cyl(DRIVE_PARAMS *drive_params, int cyl,
      void *deltas, int max_deltas)
{
   SECTOR_STATUS sector_status_list[MAX_SECTORS];
   int found_cyl = -1;
   int try, i;

   for (try = 0; try < 3 && found_cyl == -1; try++) {
      int msg_mask_hold;

      drive_read_track(drive_params, cyl, 0, deltas, max_deltas, 0);
      mfm_init_sector_status_list(sector_status_list, drive_params->num_sectors);
      // Only the position matters here, don't print the read errors
      msg_mask_hold = msg_set_err_mask(MSG_FATAL);
      mfm_decode_track(drive_params, cyl, 0, deltas, NULL, sector_status_list);
      msg_set_err_mask(msg_mask_hold);
      for (i = 0; i < drive_params->num_sectors && found_cyl != cyl; i++) {
         if ((sector_status_list[i].status & SECT_HEADER_FOUND) &&
               !(sector_status_list[i].status & SECT_BAD_HEADER)) {
            found_cyl = sector_status_list[i].cyl;
         }
      }
   }
   return found_cyl;
}

// Seek for the seek test. Exits if the drive doesn't complete the seek.
//
// drive_params: Drive parameters
// cyl: Cylinder to seek to
// seek_ms: If not NULL returns time for the seek in milliseconds
// return: 0 if ok, 1 if drive is at track 0 when it shouldn't be or isn't when
//    it should
static int seek_test_seek(DRIVE_PARAMS *drive_params, int cyl, double *seek_ms)
{
   struct timespec start, end;
   int steps = cyl - drive_current_cyl();
   int rc = 0;

   clock_gettime(CLOCK_MONOTONIC, &start);
   if (steps != 0) {
      rc = drive_step(drive_params->step_speed, steps,
         DRIVE_STEP_UPDATE_CYL, DRIVE_STEP_RET_ERR);
   }
   // Seek complete may not drop right after the step pulses. Wait and check
   // again so the next steps aren't sent while the heads are still moving.
   // This also gives time for track 0 to change.
   usleep(1000);
   if (rc == DRIVE_STEP_TIMEOUT || pru_exec_cmd(CMD_CHECK_READY, 0) != 0) {
      msg(MSG_FATAL, "Seek to cylinder %d didn't complete, seek test stopped\n",
         cyl);
      drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
      exit(1);
   }
   clock_gettime(CLOCK_MONOTONIC, &end);
   if (seek_ms != NULL) {
      *seek_ms = (end.tv_sec - start.tv_sec) * 1e3 +
         (end.tv_nsec - start.tv_nsec) / 1e6;
   }
   return rc == DRIVE_STEP_RECAL || (drive_at_track0() != 0) != (cyl == 0);
}

// Test head positioning. Seeks go back and forth between the two ends of the
// disk and get one cylinder shorter each time until they meet in the middle,
// so every cylinder is reached once per pass by a seek of a different length.
//
// If the format is known the sector headers of the first head are read after
// each seek to verify the cylinder. In all cases track 0 must only be found at
// cylinder 0, also when returning to it at the end of the pass. Nothing is
// written to the output files.
//
// drive_params: Drive parameters
// deltas: Memory array containing the raw MFM delta time transition data
// max_deltas: Size of deltas array
void drive_seek_test(DRIVE_PARAMS *drive_params, void *deltas, int max_deltas)
{
   // Work on a copy so the statistics and files of a following read aren't
   // changed
   DRIVE_PARAMS test_params;
   int num_cyl = drive_params->num_cyl;
   int verify = drive_params->controller != CONTROLLER_NONE;
   int pass, len;
   int seeks = 0, errors = 0, unreadable = 0;
   double ms, total_ms = 0, full_ms = 0, single_ms = 0;

   if (num_cyl < 2) {
      msg(MSG_FATAL, "Seek test needs at least 2 cylinders\n");
      exit(1);
   }
   if (drive_params->drive == 0) {
      drive_find(drive_params);
   }
   drive_setup(drive_params);

   test_params = *drive_params;
   test_params.extract_filename = NULL;
   test_params.transitions_filename = NULL;
   test_params.emulation_filename = NULL;
   test_params.emulation_output = 0;
   test_params.analyze_in_progress = 1;

   msg(MSG_INFO, "Seek test on cylinders 0 to %d, %d pass%s, %s\n", num_cyl - 1,
      drive_params->seek_test, drive_params->seek_test > 1 ? "es" : "",
      verify ? "checking cylinder in sector headers" :
      "format not known so only checking seek complete and track 0");
   if (verify) {
      deltas_start_thread(NULL);
      mfm_decode_setup(&test_params, 0);
   }

   for (pass = 1; pass <= drive_params->seek_test; pass++) {
      int cyl = 0;
      int dir = 1;

      for (len = num_cyl - 1; len > 0; len--) {
         int from = drive_current_cyl();
         int bad;

         cyl += dir * len;
         dir = -dir;
         msg(MSG_PROGRESS, "Pass %d cyl %4d\r", pass, cyl);
         bad = seek_test_seek(&test_params, cyl, &ms);
         seeks++;
         total_ms += ms;
         if (len == num_cyl - 1) {
            full_ms += ms;
         }
         if (len == 1) {
            single_ms += ms;
         }
         if (bad) {
            msg(MSG_ERR, "Seek from cyl %d to %d: drive at track 0\n", from, cyl);
         } else if (verify) {
            int found = seek_test_read_cyl(&test_params, cyl, deltas, max_deltas);

            if (found == -1) {
               msg(MSG_ERR, "Seek from cyl %d to %d: no readable header\n",
                  from, cyl);
               unreadable++;
            } else if (found != cyl) {
               msg(MSG_ERR, "Seek from cyl %d to %d: found cyl %d, off by %d\n",
                  from, cyl, found, found - cyl);
               bad = 1;
            }
         }
         if (bad) {
            errors++;
            // Position is wrong, start again from a known one so the
            // following seeks aren't also reported
            drive_seek_track0();
         }
      }
      // Return counting the steps. Check at cylinder 1 since a drive too close
      // to track 0 would just stop there.
      if (seek_test_seek(&test_params, 1, NULL) ||
            seek_test_seek(&test_params, 0, NULL)) {
         msg(MSG_ERR, "Track 0 not where expected after pass %d, steps were lost\n",
            pass);
         errors++;
         drive_seek_track0();
      }
   }
   if (verify) {
      deltas_stop_thread();
   }

   msg(MSG_INFO, "Seek time full stroke %.1f ms, one cylinder %.1f ms, average of all lengths %.1f ms\n",
      full_ms / drive_params->seek_test, single_ms / drive_params->seek_test,
      total_ms / seeks);
   msg(MSG_INFO, "Seek test %s: %d seeks, %d positioning errors",
      errors ? "FAILED" : "done", seeks, errors);
   if (verify) {
      msg(MSG_INFO, ", %d cylinders without readable header", unreadable);
   }
   msg(MSG_INFO, "\n");
}

// Read a track of deltas from a drive
//
// drive_params: Drive parameters
// cyl, head: Cylinder and head reading. Head is stepped to cylinder
//    and head selected
// deltas: Memory array containing the raw MFM delta time transition data
// max_deltas: Size of deltas array
// return_write_fault: Allow an asserted write fault to end a head probe.
//
// Returns 0 after starting a read or 1 for a write fault during a head probe.
int drive_read_track(DRIVE_PARAMS *drive_params, int cyl, int head, 
      void *deltas, int max_deltas, int return_write_fault) {
   int physical_head = map_logical_to_physical_head(drive_params, head);

   // Analyze can change so set it every time
   pru_write_word(MEM_PRU0_DATA, PRU0_START_TIME_CLOCKS,
      drive_params->start_time_ns / CLOCKS_TO_NS);

   drive_set_head(physical_head);
   // Some drives, such as the DMA Micro-Magnum 5/5, can reposition after head
   // select and drop seek complete until the selected head is back on track.
   if (pru_exec_cmd(CMD_CHECK_READY, 0) != 0) {
      goto command_failed;
   }

   if (cyl != drive_current_cyl()) {
      drive_step(drive_params->step_speed, cyl - drive_current_cyl(),
         DRIVE_STEP_UPDATE_CYL, DRIVE_STEP_FATAL_ERR);
   }

   if (pru_exec_cmd(CMD_READ_TRACK, 0) != 0) {
      goto command_failed;
   }
   deltas_start_read(cyl, head);
   return 0;

command_failed:
   // Selecting a nonexistent head can assert write fault and drop ready.
   if (return_write_fault && drive_has_write_fault()) {
      return 1;
   }
   drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
   exit(1);
}
