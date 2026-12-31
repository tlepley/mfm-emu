#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>

#include "msg.h"
#include "mfmx.h"
#include "mfmx/mfmx.h"


typedef struct {
   int active;
   int data_fd;
   char temp_path[128];
   uint64_t data_len;
   int32_t *logical_to_sector;
   uint32_t logical_count;
   uint32_t sectors_per_track;
   mfmx_track *tracks;
   uint32_t num_tracks;
   uint32_t cap_tracks;
   mfmx_sector *sectors;
   uint32_t num_sectors;
   uint32_t cap_sectors;
   uint32_t *track_merged_order;
   uint32_t *track_merged_count;
   uint32_t *current_read_order;
   uint8_t *current_read_seen;
   uint32_t current_read_count;
   uint32_t current_read_track_index;
   int current_read_track_valid;
} MFMX_CONTEXT;

static MFMX_CONTEXT g_mfmx;


static void reset_current_read_order(void) {
   if (g_mfmx.current_read_seen != NULL) {
      memset(g_mfmx.current_read_seen, 0, g_mfmx.sectors_per_track);
   }
   g_mfmx.current_read_count = 0;
   g_mfmx.current_read_track_valid = 0;
}

static void merge_current_read_order(void) {
   if (!g_mfmx.current_read_track_valid) {
      return;
   }

   uint32_t track_index = g_mfmx.current_read_track_index;
   uint32_t *merged = g_mfmx.track_merged_order +
      track_index * g_mfmx.sectors_per_track;
   uint32_t *merged_count = &g_mfmx.track_merged_count[track_index];
   uint32_t cursor = 0;
   uint32_t rotated_count = g_mfmx.current_read_count;
   uint32_t rotated[g_mfmx.sectors_per_track];

   if (*merged_count == 0) {
      memcpy(merged, g_mfmx.current_read_order,
         g_mfmx.current_read_count * sizeof(*merged));
      *merged_count = g_mfmx.current_read_count;
      reset_current_read_order();
      return;
   }

   uint32_t best_start = 0;
   uint32_t best_cursor = 0xffffffffu;
   for (uint32_t i = 0; i < g_mfmx.current_read_count; i++) {
      for (uint32_t j = 0; j < *merged_count; j++) {
         if (g_mfmx.current_read_order[i] == merged[j] && j < best_cursor) {
            best_start = i;
            best_cursor = j;
            break;
         }
      }
   }
   if (best_cursor != 0xffffffffu) {
      cursor = best_cursor;
      for (uint32_t i = 0; i < g_mfmx.current_read_count; i++) {
         rotated[i] = g_mfmx.current_read_order[(best_start + i) %
            g_mfmx.current_read_count];
      }
   } else {
      memcpy(rotated, g_mfmx.current_read_order,
         g_mfmx.current_read_count * sizeof(*rotated));
   }

   for (uint32_t i = 0; i < rotated_count; i++) {
      uint32_t sector_id = rotated[i];
      uint32_t j;

      if (cursor < *merged_count && merged[cursor] == sector_id) {
         cursor++;
         continue;
      }
      for (j = cursor; j < *merged_count; j++) {
         if (merged[j] == sector_id) {
            cursor = j + 1;
            break;
         }
      }
      if (j != *merged_count) {
         continue;
      }
      if (*merged_count >= g_mfmx.sectors_per_track) {
         break;
      }
      memmove(&merged[cursor + 1], &merged[cursor],
         (*merged_count - cursor) * sizeof(*merged));
      merged[cursor] = sector_id;
      (*merged_count)++;
      cursor++;
   }
   reset_current_read_order();
}

static void track_current_read_order(uint32_t track_index,
      DRIVE_PARAMS *drive_params, SECTOR_STATUS *sector_status) {

   int rel_sector = sector_status->sector - drive_params->first_sector_number;
   if (rel_sector < 0 || (uint32_t) rel_sector >= g_mfmx.sectors_per_track) {
      return;
   }

   if (g_mfmx.current_read_track_valid &&
         g_mfmx.current_read_track_index != track_index) {
      merge_current_read_order();
   }
   if (!g_mfmx.current_read_track_valid) {
      g_mfmx.current_read_track_index = track_index;
      g_mfmx.current_read_track_valid = 1;
   }
   if (g_mfmx.current_read_seen[rel_sector]) {
      return;
   }
   g_mfmx.current_read_seen[rel_sector] = 1;
   g_mfmx.current_read_order[g_mfmx.current_read_count++] =
      (uint32_t) sector_status->sector;
}

static uint32_t merged_physical_index(uint32_t track_index,
      uint32_t sector_id, uint32_t fallback_index) {
   uint32_t count = g_mfmx.track_merged_count[track_index];
   uint32_t *merged = g_mfmx.track_merged_order +
      track_index * g_mfmx.sectors_per_track;

   for (uint32_t i = 0; i < count; i++) {
      if (merged[i] == sector_id) {
         return i;
      }
   }
   return fallback_index;
}

static void grow_tracks_if_needed(void) {
   if (g_mfmx.num_tracks < g_mfmx.cap_tracks) {
      return;
   }
   uint32_t old_cap = g_mfmx.cap_tracks;
   uint32_t new_cap = g_mfmx.cap_tracks ? g_mfmx.cap_tracks * 2u : 64u;
   void *p = realloc(g_mfmx.tracks, new_cap * sizeof(*g_mfmx.tracks));
   if (p == NULL) {
      msg(MSG_FATAL, "MFMX realloc tracks failed\n");
      exit(1);
   }
   g_mfmx.tracks = p;

   p = realloc(g_mfmx.track_merged_order,
      (size_t) new_cap * g_mfmx.sectors_per_track * sizeof(*g_mfmx.track_merged_order));
   if (p == NULL) {
      msg(MSG_FATAL, "MFMX realloc track order failed\n");
      exit(1);
   }
   g_mfmx.track_merged_order = p;

   p = realloc(g_mfmx.track_merged_count,
      new_cap * sizeof(*g_mfmx.track_merged_count));
   if (p == NULL) {
      msg(MSG_FATAL, "MFMX realloc track order counts failed\n");
      exit(1);
   }
   g_mfmx.track_merged_count = p;

   memset(g_mfmx.track_merged_order +
      (size_t) old_cap * g_mfmx.sectors_per_track, 0,
      (size_t) (new_cap - old_cap) * g_mfmx.sectors_per_track *
      sizeof(*g_mfmx.track_merged_order));
   memset(g_mfmx.track_merged_count + old_cap, 0,
      (new_cap - old_cap) * sizeof(*g_mfmx.track_merged_count));

   g_mfmx.cap_tracks = new_cap;
}

static void grow_sectors_if_needed(void) {
   if (g_mfmx.num_sectors < g_mfmx.cap_sectors) {
      return;
   }
   uint32_t new_cap = g_mfmx.cap_sectors ? g_mfmx.cap_sectors * 2u : 1024u;
   void *p = realloc(g_mfmx.sectors, new_cap * sizeof(*g_mfmx.sectors));
   if (p == NULL) {
      msg(MSG_FATAL, "MFMX realloc sectors failed\n");
      exit(1);
   }
   g_mfmx.sectors = p;
   g_mfmx.cap_sectors = new_cap;
}

static uint32_t get_or_create_track(uint32_t cyl, uint32_t head) {
   uint32_t i;
   for (i = 0; i < g_mfmx.num_tracks; i++) {
      if (g_mfmx.tracks[i].cyl == cyl && g_mfmx.tracks[i].head == head) {
         return i;
      }
   }
   grow_tracks_if_needed();
   g_mfmx.tracks[g_mfmx.num_tracks].cyl = cyl;
   g_mfmx.tracks[g_mfmx.num_tracks].head = head;
   g_mfmx.tracks[g_mfmx.num_tracks].first_sector_index = g_mfmx.num_sectors;
   g_mfmx.tracks[g_mfmx.num_tracks].sector_count = 0;
   g_mfmx.tracks[g_mfmx.num_tracks].track_flags = 0;
   g_mfmx.tracks[g_mfmx.num_tracks].reserved0 = 0;
   g_mfmx.num_tracks++;
   return g_mfmx.num_tracks - 1;
}

static uint32_t canonical_physical_index(DRIVE_PARAMS *drive_params,
      SECTOR_STATUS *sector_status, uint32_t track_index) {
   if (drive_params->sector_numbers != NULL) {
      int i;
      for (i = 0; i < drive_params->num_sectors; i++) {
         if (drive_params->sector_numbers[i] == sector_status->sector) {
            return (uint32_t) i;
         }
      }
   }
   return g_mfmx.tracks[track_index].sector_count;
}

static int compare_sector_entries(const void *va, const void *vb) {
   const mfmx_sector *a = va;
   const mfmx_sector *b = vb;

   if (a->track_index != b->track_index) {
      return (a->track_index < b->track_index) ? -1 : 1;
   }
   if (a->physical_index != b->physical_index) {
      return (a->physical_index < b->physical_index) ? -1 : 1;
   }
   if (a->sector_id != b->sector_id) {
      return (a->sector_id < b->sector_id) ? -1 : 1;
   }
   return 0;
}

static int32_t logical_index_from_sector(DRIVE_PARAMS *drive_params,
      SECTOR_STATUS *sector_status) {
   if (sector_status->is_lba) {
      if (sector_status->lba_addr < 0 || (uint32_t) sector_status->lba_addr >=
            g_mfmx.logical_count) {
         return -1;
      }
      return sector_status->lba_addr;
   }

   if (sector_status->cyl < 0 || sector_status->head < 0) {
      return -1;
   }
   if (sector_status->cyl >= drive_params->num_cyl ||
         sector_status->head >= drive_params->num_head) {
      return -1;
   }
   int rel_sector = sector_status->sector - drive_params->first_sector_number;
   if (rel_sector < 0 || rel_sector >= drive_params->num_sectors) {
      return -1;
   }

   return rel_sector +
      sector_status->head * drive_params->num_sectors +
      sector_status->cyl * drive_params->num_sectors * drive_params->num_head;
}

int mfmx_is_filename(const char *filename) {
   if (filename == NULL) {
      return 0;
   }
   size_t len = strlen(filename);
   return len >= 5 && strcmp(filename + len - 5, ".mfmx") == 0;
}

int mfmx_is_active(void) {
   return g_mfmx.active;
}

void mfmx_setup(DRIVE_PARAMS *drive_params) {
   memset(&g_mfmx, 0, sizeof(g_mfmx));
   g_mfmx.data_fd = -1;
   if (!mfmx_is_filename(drive_params->extract_filename)) {
      return;
   }

   g_mfmx.logical_count = drive_params->num_cyl * drive_params->num_head *
      drive_params->num_sectors;
   g_mfmx.sectors_per_track = drive_params->num_sectors;
   g_mfmx.logical_to_sector = malloc((size_t) g_mfmx.logical_count * sizeof(int32_t));
   if (g_mfmx.logical_to_sector == NULL) {
      msg(MSG_FATAL, "MFMX alloc map failed\n");
      exit(1);
   }
   for (uint32_t i = 0; i < g_mfmx.logical_count; i++) {
      g_mfmx.logical_to_sector[i] = -1;
   }

   g_mfmx.current_read_order = malloc(
      g_mfmx.sectors_per_track * sizeof(*g_mfmx.current_read_order));
   g_mfmx.current_read_seen = malloc(g_mfmx.sectors_per_track);
   if (g_mfmx.current_read_order == NULL || g_mfmx.current_read_seen == NULL) {
      msg(MSG_FATAL, "MFMX alloc current order failed\n");
      exit(1);
   }
   reset_current_read_order();

   strcpy(g_mfmx.temp_path, "/tmp/mfmx-data-XXXXXX");
   g_mfmx.data_fd = mkstemp(g_mfmx.temp_path);
   if (g_mfmx.data_fd < 0) {
      msg(MSG_FATAL, "MFMX temp file create failed: %s\n", strerror(errno));
      exit(1);
   }
   g_mfmx.active = 1;
}

void mfmx_note_sector_header(DRIVE_PARAMS *drive_params,
      SECTOR_STATUS *sector_status) {
   if (!g_mfmx.active) {
      return;
   }

   uint32_t track_index = get_or_create_track((uint32_t) sector_status->cyl,
      (uint32_t) sector_status->head);
   track_current_read_order(track_index, drive_params, sector_status);
}

void mfmx_record_sector(DRIVE_PARAMS *drive_params, SECTOR_STATUS *sector_status,
      const uint8_t *bytes, uint32_t sector_size) {
   if (!g_mfmx.active) {
      return;
   }

   int32_t logical_index = logical_index_from_sector(drive_params, sector_status);
   int32_t existing = -1;
   if (logical_index >= 0) {
      existing = g_mfmx.logical_to_sector[logical_index];
   }

   uint32_t track_index = get_or_create_track((uint32_t) sector_status->cyl,
      (uint32_t) sector_status->head);
   uint32_t status = 0;
   if (bytes != NULL) {
      status |= MFMX_STATUS_PRESENT;
   }
   if (sector_status->status & SECT_BAD_HEADER) {
      status |= MFMX_STATUS_HEADER_BAD;
   }
   if (sector_status->status & SECT_BAD_DATA) {
      status |= MFMX_STATUS_DATA_BAD_CRC;
   }
   if (sector_status->status & SECT_SPARE_BAD) {
      status |= MFMX_STATUS_MARKED_BAD_OR_SPARE;
   }

   if (bytes != NULL &&
         write(g_mfmx.data_fd, bytes, sector_size) != (ssize_t) sector_size) {
      msg(MSG_FATAL, "MFMX write payload failed: %s\n", strerror(errno));
      exit(1);
   }

   mfmx_sector entry;
   memset(&entry, 0, sizeof(entry));
   entry.track_index = track_index;
   entry.physical_index = canonical_physical_index(drive_params,
      sector_status, track_index);
   entry.sector_id = (uint32_t) sector_status->sector;
   entry.cyl_id = (uint32_t) sector_status->cyl;
   // Keep the ID which is on the disk
   entry.head_id = (uint32_t) (drive_params->header_heads_specified ?
      drive_params->header_heads[sector_status->head] : sector_status->head);
   entry.sector_size = sector_size;
   entry.status = status;
   entry.retry_count = 0;
   entry.data_offset = g_mfmx.data_len;
   entry.data_length = 0;
   entry.data_crc32 = 0;

   if (bytes != NULL) {
      entry.data_length = sector_size;
      entry.data_crc32 = mfmx_crc32(0, bytes, sector_size);
      g_mfmx.data_len += sector_size;
   }

   if (existing >= 0) {
      if (bytes == NULL) {
         return;
      }
      entry.physical_index = g_mfmx.sectors[existing].physical_index;
      entry.track_index = g_mfmx.sectors[existing].track_index;
      g_mfmx.sectors[existing] = entry;
   } else {
      grow_sectors_if_needed();
      g_mfmx.sectors[g_mfmx.num_sectors] = entry;
      if (logical_index >= 0) {
         g_mfmx.logical_to_sector[logical_index] = (int32_t) g_mfmx.num_sectors;
      }
      g_mfmx.num_sectors++;
      g_mfmx.tracks[track_index].sector_count++;
   }
}

void mfmx_finish_track_read(DRIVE_PARAMS *drive_params, int cyl, int head) {
   (void) drive_params;
   (void) cyl;
   (void) head;

   if (!g_mfmx.active) {
      return;
   }
   merge_current_read_order();
}

// Fix the data of a track for --xebec_skew. The controller transfers the data
// that follows the next header, so the data read after the header at physical
// position p belongs to the sector at position p-1. The track is circular so
// the data after the first header belongs to the last sector.
// The physical order merged over all the reads of the track is used so a
// header missed in one read doesn't shift the data of the following sectors.
// Header information (id, status, physical position) stays with the sector
// entry, only the data and data status are moved.
//
// drive_params: Drive parameters
// track_index: Track to fix
static void apply_track_skew(DRIVE_PARAMS *drive_params, uint32_t track_index) {
   const uint32_t data_status = MFMX_STATUS_PRESENT | MFMX_STATUS_DATA_BAD_CRC;
   uint32_t ns = g_mfmx.sectors_per_track;
   uint32_t cyl = g_mfmx.tracks[track_index].cyl;
   uint32_t head = g_mfmx.tracks[track_index].head;
   uint32_t count = g_mfmx.track_merged_count[track_index];
   uint32_t *order = g_mfmx.track_merged_order + track_index * ns;
   // Indexed by relative sector the data followed, value is relative sector
   // the data belongs to or -1 if unknown
   int32_t map[ns];

   if (cyl >= (uint32_t) drive_params->num_cyl ||
         head >= (uint32_t) drive_params->num_head) {
      return;
   }
   for (uint32_t i = 0; i < ns; i++) {
      map[i] = -1;
   }
   if (count == ns) {
      for (uint32_t i = 0; i < ns; i++) {
         map[order[i] - drive_params->first_sector_number] =
            order[(i + ns - 1) % ns] - drive_params->first_sector_number;
      }
   } else if (drive_params->sector_numbers != NULL) {
      for (uint32_t i = 0; i < ns; i++) {
         map[drive_params->sector_numbers[i] - drive_params->first_sector_number] =
            drive_params->sector_numbers[(i + ns - 1) % ns] -
            drive_params->first_sector_number;
      }
      msg(MSG_INFO, "Skew: only %u of %u headers found cyl %u head %u, using interleave\n",
         count, ns, cyl, head);
   } else {
      // We don't know where the missing headers are so which sector the data
      // read belongs to
      msg(MSG_ERR, "Skew: only %u of %u headers found cyl %u head %u, track data marked bad\n",
         count, ns, cyl, head);
   }

   uint32_t base = (cyl * drive_params->num_head + head) * ns;
   int32_t idx[ns];
   mfmx_sector old[ns];

   for (uint32_t i = 0; i < ns; i++) {
      idx[i] = g_mfmx.logical_to_sector[base + i];
      if (idx[i] >= 0) {
         mfmx_sector *e = &g_mfmx.sectors[idx[i]];
         old[i] = *e;
         e->status = (e->status & ~data_status) | MFMX_STATUS_DATA_BAD_CRC;
         e->data_length = 0;
         e->data_crc32 = 0;
      }
   }

   for (uint32_t i = 0; i < ns; i++) {
      int32_t to = map[i];
      if (to < 0 || (uint32_t) to >= ns || idx[i] < 0) {
         continue;
      }
      if (idx[to] < 0) {
         // Data found for a sector whose header was never seen
         SECTOR_STATUS st;
         memset(&st, 0, sizeof(st));
         st.cyl = cyl;
         st.head = head;
         st.sector = to + drive_params->first_sector_number;
         st.status = SECT_BAD_HEADER | SECT_BAD_DATA;
         mfmx_record_sector(drive_params, &st, NULL, old[i].sector_size);
         idx[to] = g_mfmx.logical_to_sector[base + to];
      }
      mfmx_sector *dst = &g_mfmx.sectors[idx[to]];
      dst->status = (dst->status & ~data_status) | (old[i].status & data_status);
      dst->data_offset = old[i].data_offset;
      dst->data_length = old[i].data_length;
      dst->data_crc32 = old[i].data_crc32;
   }
}

void mfmx_done(DRIVE_PARAMS *drive_params) {
   if (!g_mfmx.active) {
      return;
   }

   mfmx_header header;
   mfmx_track *sorted_tracks = NULL;
   mfmx_sector *sorted_sectors = NULL;
   uint32_t sector_cursor = 0;
   uint32_t i;
   memset(&header, 0, sizeof(header));

   if (drive_params->xebec_skew) {
      // Tracks can be added by apply_track_skew so use count before
      uint32_t num_tracks = g_mfmx.num_tracks;
      for (i = 0; i < num_tracks; i++) {
         apply_track_skew(drive_params, i);
      }
   }

   if (g_mfmx.num_tracks > 0) {
      sorted_tracks = malloc((size_t) g_mfmx.num_tracks * sizeof(*sorted_tracks));
      if (sorted_tracks == NULL) {
         msg(MSG_FATAL, "MFMX alloc sorted tracks failed\n");
         exit(1);
      }
   }
   if (g_mfmx.num_sectors > 0) {
      sorted_sectors = malloc((size_t) g_mfmx.num_sectors * sizeof(*sorted_sectors));
      if (sorted_sectors == NULL) {
         msg(MSG_FATAL, "MFMX alloc sorted sectors failed\n");
         exit(1);
      }
   }

   for (i = 0; i < g_mfmx.num_tracks; i++) {
      uint32_t j;
      uint32_t count = 0;

      sorted_tracks[i] = g_mfmx.tracks[i];
      sorted_tracks[i].first_sector_index = sector_cursor;

      for (j = 0; j < g_mfmx.num_sectors; j++) {
         if (g_mfmx.sectors[j].track_index != i) {
            continue;
         }
         sorted_sectors[sector_cursor + count] = g_mfmx.sectors[j];
         sorted_sectors[sector_cursor + count].physical_index = merged_physical_index(
            i, sorted_sectors[sector_cursor + count].sector_id,
            sorted_sectors[sector_cursor + count].physical_index);
         count++;
      }
      if (count != g_mfmx.tracks[i].sector_count) {
         msg(MSG_FATAL, "MFMX sector count mismatch for track %u\n", i);
         exit(1);
      }
      if (count > 1) {
         qsort(&sorted_sectors[sector_cursor], count,
            sizeof(*sorted_sectors), compare_sector_entries);
      }
      sector_cursor += count;
   }

   // Write the data blob in sector table order and drop data replaced by
   // later reads. old_data_offset is where the data is in the temp file.
   uint64_t *old_data_offset = NULL;
   uint64_t data_len = 0;
   if (g_mfmx.num_sectors > 0) {
      old_data_offset = malloc((size_t) g_mfmx.num_sectors * sizeof(*old_data_offset));
      if (old_data_offset == NULL) {
         msg(MSG_FATAL, "MFMX alloc data offsets failed\n");
         exit(1);
      }
   }
   for (i = 0; i < g_mfmx.num_sectors; i++) {
      old_data_offset[i] = sorted_sectors[i].data_offset;
      sorted_sectors[i].data_offset = data_len;
      data_len += sorted_sectors[i].data_length;
   }

   const uint64_t len_track_table =
      (uint64_t) g_mfmx.num_tracks * MFMX_TRACK_ENTRY_SIZE;
   const uint64_t len_sector_table =
      (uint64_t) g_mfmx.num_sectors * MFMX_SECTOR_ENTRY_SIZE;

   memcpy(header.magic, MFMX_MAGIC, 4);
   header.version_major = MFMX_VERSION_MAJOR;
   header.version_minor = MFMX_VERSION_MINOR;
   header.flags = 0;
   header.encoding_type = MFMX_ENCODING_MFM;
   header.cylinders = (uint32_t) drive_params->num_cyl;
   header.heads = (uint32_t) drive_params->num_head;
   header.nominal_sectors_per_track = (uint32_t) drive_params->num_sectors;
   header.nominal_sector_size = (uint32_t) drive_params->sector_size;
   header.track_count = g_mfmx.num_tracks;
   header.sector_count = g_mfmx.num_sectors;
   header.off_track_table = MFMX_HEADER_SIZE;
   header.off_sector_table = header.off_track_table + len_track_table;
   header.off_data_blob = header.off_sector_table + len_sector_table;
   header.len_track_table = len_track_table;
   header.len_sector_table = len_sector_table;
   header.len_data_blob = data_len;
   header.off_text_block = header.off_data_blob + header.len_data_blob;
   header.len_text_block = 0;

   // Header and tables are encoded together then written in one go
   size_t table_len = MFMX_HEADER_SIZE + (size_t) len_track_table +
      (size_t) len_sector_table;
   uint8_t *table = malloc(table_len);
   if (table == NULL) {
      msg(MSG_FATAL, "MFMX alloc tables failed\n");
      exit(1);
   }
   uint8_t *p = table;
   mfmx_encode_header(&header, p);
   p += MFMX_HEADER_SIZE;
   for (i = 0; i < g_mfmx.num_tracks; i++, p += MFMX_TRACK_ENTRY_SIZE) {
      mfmx_encode_track(&sorted_tracks[i], p);
   }
   for (i = 0; i < g_mfmx.num_sectors; i++, p += MFMX_SECTOR_ENTRY_SIZE) {
      mfmx_encode_sector(&sorted_sectors[i], p);
   }

   int out = open(drive_params->extract_filename, O_WRONLY | O_CREAT | O_TRUNC, 0664);
   if (out < 0) {
      msg(MSG_FATAL, "MFMX output open failed: %s\n", strerror(errno));
      exit(1);
   }

   if (write(out, table, table_len) != (ssize_t) table_len) {
      msg(MSG_FATAL, "MFMX write header and tables failed: %s\n", strerror(errno));
      exit(1);
   }
   free(table);

   uint8_t buf[MAX_SECTOR_SIZE];
   for (i = 0; i < g_mfmx.num_sectors; i++) {
      uint32_t len = sorted_sectors[i].data_length;
      if (len == 0) {
         continue;
      }
      if (len > sizeof(buf)) {
         msg(MSG_FATAL, "MFMX sector data too large %u\n", len);
         exit(1);
      }
      if (pread(g_mfmx.data_fd, buf, len, old_data_offset[i]) != (ssize_t) len) {
         msg(MSG_FATAL, "MFMX read temp data failed: %s\n", strerror(errno));
         exit(1);
      }
      if (write(out, buf, len) != (ssize_t) len) {
         msg(MSG_FATAL, "MFMX write data blob failed: %s\n", strerror(errno));
         exit(1);
      }
   }

   close(out);
   close(g_mfmx.data_fd);
   unlink(g_mfmx.temp_path);
   free(sorted_tracks);
   free(sorted_sectors);
   free(old_data_offset);
   free(g_mfmx.current_read_order);
   free(g_mfmx.current_read_seen);
   free(g_mfmx.track_merged_order);
   free(g_mfmx.track_merged_count);
   free(g_mfmx.logical_to_sector);
   free(g_mfmx.tracks);
   free(g_mfmx.sectors);
   memset(&g_mfmx, 0, sizeof(g_mfmx));
}
