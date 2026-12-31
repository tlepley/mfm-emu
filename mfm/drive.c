// This module is routines for controlling the disk drive.
// drive_select selects the specified drive or none.
// drive_set_head sets the head select lines to select the specified head.
// drive_seek_track0 returns the head to track 0.
// drive_setup sets up the drive for reading.
// drive_read_disk reads the disk drive.
// drive_current_cyl gets the current cylinder the drive heads are on
// drive_rpm get drive rpm
// drive_read_track read a track of deltas from a drive. It steps the
//    head if necessary.
// drive_step steps the head the requested number of cylinders.
// drive_is_file: Indicate if real drive or reading from file
// drive_enable_recovery: Set the recovery line active/inactive
// drive_has_write_fault: Return true if drive has write fault
// 
// The drive must be at track 0 on startup or drive_seek_track0 called.
//
// 06/02/2023 DJG Fixed write fault error reading NEC drive
// 07/05/2019 DJG Added support for using recovery signal
// 03/22/2019 DJG Added REV C support
// 09/01/2018 DJG Drive 0 is valid for drive_select(), don't drive
//    and select lines
// 08/05/2018 DJG Drive 0 invalid for drive_select()
// 05/06/2018 DJG Adjustement to try to make Syquest disks work better
// 03/09/2018 DJG Make sure correct setup script run so pins are in correct
//    direction.
// 10/02/2016 DJG Rob Jarratt change for DEC RD drives to detect when
//    it recalibrates back to track 0 when stepping past end
// 02/20/2016 DJG Split for drive reading and writing
// 01/06/2016 DJG Detect reversed J4 cable
// 12/24/2015 DJG Fix comment
// 07/30/2015 DJG Added support for revision B board.
// 05/16/2015 DJG Changes for drive_file.c
//
// Copyright 2014-2023 David Gesswein.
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


// The cylinder the drive heads are at
static int current_cyl;

// Maximum steps when returning to track 0. More than MFM/RLL drives
// cylinders. Prevents stepping forever against the stop if the drive never
// signals track 0.
#define TRACK0_MAX_STEPS 1280

// Activate drive selects to select specified drive
//
// drive: drive number to select (1-4) or zero to select none.
void drive_select(int drive)
{
   char *drive_pins[3][4] = {
         {"/sys/class/gpio/gpio22/direction",
         "/sys/class/gpio/gpio23/direction",
         "/sys/class/gpio/gpio26/direction",
         "/sys/class/gpio/gpio27/direction"},

         {"/sys/class/gpio/gpio22/direction",
         "/sys/class/gpio/gpio23/direction",
         "/sys/class/gpio/gpio26/direction",
         "/sys/class/gpio/gpio27/direction"},

         {"/sys/class/gpio/gpio46/direction",
         "/sys/class/gpio/gpio15/direction",
         "/sys/class/gpio/gpio26/direction",
         "/sys/class/gpio/gpio27/direction"}
   };
   static int first_time = 1;
   static int fd[4];
   int i;
   int board_revision;

   board_revision = board_get_revision();

   if (drive < 0 || drive > 4) {
      msg(MSG_FATAL, "Invalid drive %d\n", drive);
      exit(1);
   }
   // Open the files once
   if (first_time) {
      int rc;
      char buf[100];

      first_time = 0;
      for (i = 0; i < 4; i++) {
         fd[i] = open(drive_pins[board_revision][i], O_RDWR);
         if (fd[i] < 0) {
            msg(MSG_FATAL, "Unable to open pin %s, did you run the setup script?\n", drive_pins[board_revision][i]);
            exit(1);
         }
      }
      i = 0;
      // Make sure correct setup run
      rc = read(fd[i], buf, sizeof(buf));
      if (rc != 4) {
         if (rc < 0) {
            msg(MSG_FATAL, "Error reading pin %s, did you run the setup script?\n", drive_pins[board_revision][i]);
            exit(1);
         }
         // Remove newline
         if (rc > 1) {
            buf[rc-1] = 0;
         }
         msg(MSG_FATAL, "Wrong pin setting pin %s - %s, must reboot between reading and emulation.\n", drive_pins[board_revision][i], buf);
         exit(1);
      }
   }
   // Set the signals to the correct state
   for (i = 0; i < 4; i++) {
      if (drive == (i + 1)) {
         write(fd[i], "high", 4); // Signal is active low with inverting driver
      } else {
         write(fd[i], "low", 3); 
      }
   }
   usleep(10); // Allow lines to settle
}

// Time to wait after a head change before trusting seek complete
static int head_settle_ms = 1;

// Set the time to wait after a head change
//
// ms: Time in milliseconds
void drive_set_head_settle(int ms)
{
   head_settle_ms = ms;
}

// Select the disk head. Head 0-15 supported. The MSB of head select
// is reduced write current on older drives but since we aren't writing
// we don't have to worry about it.
//
// head: Head to select 0-15
void drive_set_head(int head)
{
   char *head_pins[3][4] = {
      {
         "/sys/class/gpio/gpio2/direction",
         "/sys/class/gpio/gpio3/direction",
         "/sys/class/gpio/gpio4/direction",
         "/sys/class/gpio/gpio5/direction"
      },
      {
         "/sys/class/gpio/gpio8/direction",
         "/sys/class/gpio/gpio9/direction",
         "/sys/class/gpio/gpio10/direction",
         "/sys/class/gpio/gpio11/direction"
      },
      {
         "/sys/class/gpio/gpio8/direction",
         "/sys/class/gpio/gpio9/direction",
         "/sys/class/gpio/gpio10/direction",
         "/sys/class/gpio/gpio11/direction"
      }
   };
   static int first_time = 1;
   static int fd[4];
   static int last_head = -1;
   int i;
   int board_revision;

   board_revision = board_get_revision();
   if (head < 0 || head > 15) {
      msg(MSG_FATAL, "Invalid head %d\n", head);
      exit(1);
   }
   // Open the files once
   if (first_time) {
      for (i = 0; i < 4; i++) {
         fd[i] = open(head_pins[board_revision][i], O_WRONLY);
         if (fd[i] < 0) {
            msg(MSG_FATAL, "Unable to open pin %s\n", 
               head_pins[board_revision][i]);
            exit(1);
         }
      }
      first_time = 0;
   }
   // Set the signals to the correct state
   for (i = 0; i < 4; i++) {
      if (head & (1 << i)) {
         write(fd[i], "high", 4); // Signal is active low with inverting driver
      } else {
         write(fd[i], "low", 3);
      }
   }
   usleep(10); // Allow lines to settle
   // The DMA Micro-Magnum 5/5 repositions the heads after a head change. Its
   // OEM manual allows up to 200 us for seek complete to go false (4.5.2.1),
   // and steps sent more than 200 us after the change are ignored until it is
   // true again (4.5.1.4.2). Wait well past that so a following
   // CMD_CHECK_READY can't see the old seek complete and let a step be lost.
   // Between its fixed disk and cartridge this isn't enough, the heads were
   // still moving with seek complete true. The manual gives up to 16 ms to
   // regain track following (4.5.1.3), use --head_settle to wait for it.
   if (head != last_head) {
      usleep(head_settle_ms * 1000);
      last_head = head;
   }
}

// Returns non zero if track 0 signal is active (zero)
int drive_at_track0(void)
{
   static int fd = -1;
   char str[128];
   int pin;
   if (fd == -1) {
      if (board_get_revision() == 2) {
         pin = GPIO3_TRACK_0_BIT_REVC + GPIO3_START_PIN;
      } else {
         pin = GPIO0_TRACK_0_BIT;
      }
      sprintf(str, "/sys/class/gpio/gpio%d/value", pin);
      fd = open(str, O_RDONLY);
      if (fd < 0) {
         msg(MSG_FATAL, "Unable to open pin %d\n", pin);
         exit(1);
      }
   }
   // Make sure drive ready and seek complete before checking track0
   if (pru_exec_cmd(CMD_CHECK_READY, 0)) {
      drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
      exit(1);
   }

   pread(fd, str, sizeof(str), 0);
   // 0 is at track 0
   return str[0] == '0';
}

// Return the heads to track 0. This is slow so if you know what track you
// are on use a normal seek.
// Step one cylinder at a time with the slow (ST506) step timing and wait for
// seek complete before checking track 0. Drives with buffered seeks may not
// drop seek complete right after the step pulse so sending the next pulse
// as soon as seek complete is seen can send all the pulses before the heads
// move. Found on a Shugart SA706, return to track 0 from cylinder 319 failed.
void drive_seek_track0(void)
{
   int steps;

   for (steps = 0; !drive_at_track0(); steps++) {
      if (steps >= TRACK0_MAX_STEPS) {
         msg(MSG_FATAL,"Failed to reach track 0 after %d steps. Try power cycling the drive\n",
            TRACK0_MAX_STEPS);
         exit(1);
      }
      if (pru_exec_cmd(CMD_SEEK_SLOW, -1) != 0) {
         drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
         exit(1);
      }
   }
   current_cyl = 0;
}

// Step requested number of cylinders
// buffered_seek: nonzero if drive supports buffered seeks
// steps: Number of cylinders to step, negative is towards lower cylinder
// update_cyl: Non zero if internal current cylinder should be updated
// err_fatal: If set a timeout error will terminate, otherwise returned
//    as SEEK_TIMEOUT. SEEK_RECAL indicates the drive recalibrated to track 0
int drive_step(int step_speed, int steps, int update_cyl, int err_fatal) {
   int seek_cmd;
   int rc;
   int wait_count = 0, ready = 0;
   int start_cyl = current_cyl;

   if (update_cyl == DRIVE_STEP_UPDATE_CYL) {
      current_cyl += steps;
   }
   if (step_speed == DRIVE_STEP_FAST) {
      seek_cmd = CMD_SEEK_FAST;
   } else {
      seek_cmd = CMD_SEEK_SLOW;
   }
   if ((rc = pru_exec_cmd(seek_cmd, steps)) != 0) {
      if (err_fatal) {
         msg(MSG_FATAL,"seek command failed\n");
         drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
         exit(1);
      } else {
         // Wait for seek complete for 10 seconds. This prevents errors if we
         // next read the disk
         while (wait_count++ < 100 && !ready) {
            // Bit is active low
            ready = !(drive_get_drive_status() & BIT_MASK(R31_SEEK_COMPLETE_BIT));
            usleep(100000);
         }
      }
      rc = DRIVE_STEP_TIMEOUT;
   }

   if (drive_at_track0() && start_cyl != 0 && current_cyl != 0) {
      msg(MSG_INFO, "Disk has recalibrated to track 0\n");
      current_cyl = 0;
      rc = DRIVE_STEP_RECAL;
   }

   return rc;
}

// Get current cylinder
int drive_current_cyl() {
   return current_cyl;
}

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

// Select drive, check if drive is ready and then return to track zero if needed
//
// drive_params: Drive parameters
void drive_setup(DRIVE_PARAMS *drive_params)
{
   // Turn off recovery mode
   drive_enable_recovery(0);

   // Make sure head lines valid. NEC D5124 generates write fault if invalid
   // head selected. With head_map, select the first logical head's physical
   // head before checking ready or seeking track 0.
   drive_set_head(map_logical_to_physical_head(drive_params, 0));

   drive_select(drive_params->drive);

   if (pru_exec_cmd(CMD_CHECK_READY, 0)) {
      msg(MSG_INFO,"Initial drive ready check failed\n");
      drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
      exit(1);
   }

   if (!drive_at_track0()) {
      msg(MSG_INFO, "Returning to track 0\n");
      drive_seek_track0();
   }
}

// Step through all the drive selects to find the drive. Exits if not found.
//
// drive_params: Drive parameters, drive is set to the select found
void drive_find(DRIVE_PARAMS *drive_params)
{
   int ready = 0;
   int i;

   for (i = 1; i <= 4 && !ready; i++) {
      int wait_count = 0;
      drive_params->drive = i;
      drive_select(drive_params->drive);

      // Wait up to 100 ms for drive to be selected
      while (wait_count++ < 100 && !ready) {
         usleep(1000);
         // Bit is active low
         ready = !(drive_get_drive_status() & BIT_MASK(R31_DRIVE_SEL));
      }
   }
   if (ready) {
      msg(MSG_INFO,"Found drive at select %d\n",drive_params->drive);
   } else {
      msg(MSG_INFO,"Unable to find drive. If just powered on retry in 30 seconds\n");
      exit(1);
   }
}

// Move the heads to the landing zone cylinder. Stepper drives like the
// Shugart SA706/SA712 don't park themselves at power off. We return to
// track 0 first so the park works even if the current cylinder is wrong.
//
// drive_params: Drive parameters
void drive_park(DRIVE_PARAMS *drive_params)
{
   int rc;

   if (drive_params->drive == 0) {
      drive_find(drive_params);
   }
   drive_setup(drive_params);
   msg(MSG_INFO, "Parking heads at cylinder %d\n", drive_params->park_cyl);
   rc = drive_step(drive_params->step_speed, drive_params->park_cyl,
      DRIVE_STEP_UPDATE_CYL, DRIVE_STEP_RET_ERR);
   // Give time for track0 to change before we check
   usleep(1000);
   if (rc == DRIVE_STEP_TIMEOUT || drive_at_track0()) {
      msg(MSG_FATAL, "Seek to cylinder %d failed, heads not parked\n",
         drive_params->park_cyl);
      drive_print_drive_status(MSG_FATAL, drive_get_drive_status());
      exit(1);
   }
   msg(MSG_INFO, "Heads parked, the drive can be powered off\n");
}

// Return the drive status value. See print routine for bit definitions.
uint32_t drive_get_drive_status(void)
{
   return pru_read_word(MEM_PRU0_DATA, PRU0_STATUS);
}

// Decodes and prints the disk status value from the PRU.
//
// status: Disk status value (from pru_get_drive_status)
void drive_print_drive_status(int level, uint32_t status)
{
   struct {
      char *desc;
      int bit;
   } reg_bits[] = {
         {"Write fault", R31_WRITE_FAULT_BIT},
         {"Seek complete", R31_SEEK_COMPLETE_BIT},
         {"Index", R31_INDEX_BIT},
         {"Ready", R31_READY_BIT},
         {"Drive selected", R31_DRIVE_SEL},
 // TODO        {"Track 0", R31_TRACK_0}
   };
   int n;

   for (n = 0; n < ARRAYSIZE(reg_bits); n++) {
      // Control lines are active low
      if (status & (1 << reg_bits[n].bit)) {
         msg(level, "Not %s \n", reg_bits[n].desc);
      } else {
         msg(level, "%s \n", reg_bits[n].desc);
      }
   }
}

// Return true if write fault is active on drive
int drive_has_write_fault(void) {
   // Status bits are active low so invert before checking
   return ~drive_get_drive_status() & (1 << R31_WRITE_FAULT_BIT);
}

// Print the drive Revolutions Per Minute (RPM)
// return drive RPM
double drive_rpm(void) {
   if (pru_exec_cmd(CMD_RPM, 0) == 0) {
      return(200e6 / pru_get_cmd_data() * 60);
   } else {
      msg(MSG_FATAL, "Drive RPM failed\n");
      if ((pru_read_word(MEM_PRU0_DATA, PRU0_STATUS) & 
         ((1 << R31_INDEX_BIT) | (1 << R31_WRITE_FAULT_BIT))) == 0) {
         msg(MSG_FATAL, "Is J4 cable plugged in backward?\n");
      }
      exit(1);
   }
}

// Activate recovery mode if enable non zero
//
// enable: Non zero value to enable recovery mode, 0 normal mode
void drive_enable_recovery(int enable)
{
   char *pin = "/sys/class/gpio/gpio31/direction";
   static int first_time = 1;
   static int fd;

   // Open the files once
   if (first_time) {
      first_time = 0;
      fd = open(pin, O_RDWR);
      if (fd < 0) {
         msg(MSG_FATAL, "Unable to open pin %s, did you run the setup script?\n", pin);
         exit(1);
      }
   }
   if (enable) {
      write(fd, "high", 4); // Signal is active low with inverting driver
   } else {
      write(fd, "low", 3); 
   }
   usleep(100); // Allow lines to settle
}
