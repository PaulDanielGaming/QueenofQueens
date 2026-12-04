/******************************************************************************/
/* Mednafen NEC PC-FX Emulation Module                                        */
/******************************************************************************/
/* pcfx.cpp:
**  Copyright (C) 2006-2017 Mednafen Team
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of the GNU General Public License
** as published by the Free Software Foundation; either version 2
** of the License, or (at your option) any later version.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
** GNU General Public License for more details.
**
** You should have received a copy of the GNU General Public License
** along with this program; if not, write to the Free Software Foundation, Inc.,
** 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
*/

#include "pcfx.h"
#include "soundbox.h"
#include "input.h"
#include "king.h"
#include "timer.h"
#include "interrupt.h"
#include "debug.h"
#include "rainbow.h"
#include "huc6273.h"
#include "fxscsi.h"
#include <mednafen/cdrom/scsicd.h>
#include <mednafen/mempatcher.h>
#include <mednafen/cdrom/CDInterface.h>
#include <mednafen/hash/md5.h>
#include <mednafen/FileStream.h>
#include <mednafen/compress/GZFileStream.h>

#include <trio/trio.h>

namespace MDFN_IEN_PCFX
{

/* FIXME:  soundbox, vce, vdc, rainbow, and king store wait states should be 4, not 2, but V810 has write buffers which can mask wait state penalties.
  This is a hack to somewhat address the issue, but to really fix it, we need to handle write buffer emulation in the V810 emulation core itself.
*/
static std::vector<CDInterface*> *cdifs = NULL;

V810 PCFX_V810;

static uint8 *BIOSROM = NULL; 	// 1MB
static uint8 *RAM = NULL; 	// 2MB
static uint8 *FXSCSIROM = NULL;	// 512KiB

static uint32 RAM_LPA;		// Last page access

static const int RAM_PageSize = 2048;
static const int RAM_PageNOTMask = ~(RAM_PageSize - 1);

static uint16 Last_VDC_AR[2];

// Memory and port costs measured on a real PC-FX with diagnostic disc D3, test 03 (one-instruction loops timed by the
// V810's timer, interrupts off, cache on; 60 fps capture at 720x480, 2026-11-29).  Console against stock Mednafen, CPU
// clocks an instruction once the loop's own 6.0 is taken off: LD.W work RAM 5.1 / 3.0, ST.W work RAM 3.0 / 1.0, two
// LD.Ws 512 KB apart (a new DRAM row each) 13.2 / 11.0, LD.H BIOS ROM 6.1 / 5.0, IN.H HuC6261 status 8.2 / 7.0, OUT.H
// HuC6270 VRAM 10.2 (12.6 in burst mode) / 3.0, MUL 14.0 / 13.0, DIV 39.0 / 38.0.  The RAM and ROM charges apply to
// data accesses only (PCFX_V810.InstrFetch is set for instruction fetches in the accurate-mode core); the fast-mode
// core does not fetch through these handlers.
static uint32 RAMWaitClocks = 0;	// pcfx.ram_wait_clocks: each work RAM data access
static uint32 RAMRowClocks = 3;		// pcfx.ram_row_clocks: a work RAM data access on a new DRAM row (fetches keep 3)
static uint32 ROMWaitClocks = 0;	// pcfx.rom_wait_clocks: each BIOS ROM data access, over the stock 2
static uint32 VCEReadExtraClocks = 0;	// pcfx.vce_read_clocks: each HuC6261 port read, over the stock 4
static uint32 VDCWritePace = 0;		// pcfx.vdc_write_pace: clocks from a HuC6270 VRAM data write to the chip taking the next
static v810_timestamp_t VDCWriteFreeTS[2];	// when each HuC6270 takes its next VRAM data write
static uint32 VDCReadPace = 0;		// pcfx.vdc_read_pace: clocks from a HuC6270 VRAM read (VRR read or MARR write) until the next word is ready
static v810_timestamp_t VDCReadFreeTS[2];	// when each HuC6270 has its next VRAM read word ready

// A CPU halfword write to a HuC6270 data port (port or memory-mapped) while the address register selects VWR
// (register 2): wait until the chip takes it, then charge the pace from there.  Byte writes are not paced (not measured).
static INLINE void VDCWritePaceCheck(v810_timestamp_t &timestamp, const unsigned chip)
{
 if(!VDCWritePace || (Last_VDC_AR[chip] & 0x1F) != 0x02)
  return;

 if(timestamp < VDCWriteFreeTS[chip])
  timestamp = VDCWriteFreeTS[chip];

 VDCWriteFreeTS[chip] = timestamp + 2 + VDCWritePace;
}

// A CPU halfword read of a HuC6270 data port while the address register selects VRR (register 2): wait until the
// chip has the word ready, then the chip fetches the next one, ready the pace later.  A write of MARR (register 1)
// starts the first fetch.  Console basis: diagnostic disc D4 test 11 on a real PC-FX (60 fps capture at 720x480,
// 2026-11-30): back-to-back IN.H from VRR 23.7 to 24.0 clocks in display, blanking and burst mode, against 7.0 stock;
// the status register 7.0 on both.
static INLINE void VDCReadPaceCheck(v810_timestamp_t &timestamp, const unsigned chip)
{
 if(!VDCReadPace || (Last_VDC_AR[chip] & 0x1F) != 0x02)
  return;

 if(timestamp < VDCReadFreeTS[chip])
  timestamp = VDCReadFreeTS[chip];

 VDCReadFreeTS[chip] = timestamp + 4 + VDCReadPace;
}

static INLINE void VDCMARRWriteCheck(v810_timestamp_t timestamp, const unsigned chip)
{
 if(VDCReadPace && (Last_VDC_AR[chip] & 0x1F) == 0x01)
  VDCReadFreeTS[chip] = timestamp + 2 + VDCReadPace;
}

static bool WantHuC6273 = false;

//static 
VDC *fx_vdc_chips[2];


static uint32 RAMSize;
static uint32 RAMSizeBits;
static uint32 BackupSize;
static uint32 BackupSizeBits;
static uint32 ExBackupSize;
static uint32 ExBackupSizeBits;
static uint16 BackupControl;
static uint8 BackupRAM[0x20000], ExBackupRAM[8388608];
static uint8 ExBusReset; // I/O Register at 0x0700

static bool BRAMDisabled;	// Cached at game load, don't remove this caching behavior or save game loss may result(if we ever get a GUI).

//
// Set BackupSignalDirty to true on writes to BackupRAM[] and ExBackupRAM[], and on save state load.
// Set to false on save game load, and on periodic evaluation during emulation.
//
// Set BackupSaveDelay to 0 on save game load.
//
static bool BackupSignalDirty;
static uint32 BackupSaveDelay;

static void SaveBackupMemory(void);

// Checks to see if this main-RAM-area access
// is in the same DRAM page as the last access.
#define RAMLPCHECK	\
{					\
  if(!PCFX_V810.InstrFetch)		\
   timestamp += RAMWaitClocks;		\
  if((A & RAM_PageNOTMask) != RAM_LPA)	\
  {					\
   timestamp += PCFX_V810.InstrFetch ? 3 : RAMRowClocks;	\
   RAM_LPA = A & RAM_PageNOTMask;	\
  }					\
}

static v810_timestamp_t next_pad_ts, next_timer_ts, next_adpcm_ts, next_king_ts;

void PCFX_FixNonEvents(void)
{
 if(next_pad_ts & 0x40000000)
  next_pad_ts = PCFX_EVENT_NONONO;

 if(next_timer_ts & 0x40000000)
  next_timer_ts = PCFX_EVENT_NONONO;

 if(next_adpcm_ts & 0x40000000)
  next_adpcm_ts = PCFX_EVENT_NONONO;

 if(next_king_ts & 0x40000000)
  next_king_ts = PCFX_EVENT_NONONO;
}

void PCFX_Event_Reset(void)
{
 next_pad_ts = PCFX_EVENT_NONONO;
 next_timer_ts = PCFX_EVENT_NONONO;
 next_adpcm_ts = PCFX_EVENT_NONONO;
 next_king_ts = PCFX_EVENT_NONONO;
}

static INLINE uint32 CalcNextTS(void)
{
 v810_timestamp_t next_timestamp = next_king_ts;

 if(next_timestamp > next_pad_ts)
  next_timestamp  = next_pad_ts;

 if(next_timestamp > next_timer_ts)
  next_timestamp = next_timer_ts;

 if(next_timestamp > next_adpcm_ts)
  next_timestamp = next_adpcm_ts;

 return(next_timestamp);
}

static void RebaseTS(const v810_timestamp_t timestamp, const v810_timestamp_t new_base_timestamp)
{
 assert(next_pad_ts > timestamp);
 assert(next_timer_ts > timestamp);
 assert(next_adpcm_ts > timestamp);
 assert(next_king_ts > timestamp);

 next_pad_ts -= (timestamp - new_base_timestamp);
 next_timer_ts -= (timestamp - new_base_timestamp);
 next_adpcm_ts -= (timestamp - new_base_timestamp);
 next_king_ts -= (timestamp - new_base_timestamp);

 for(unsigned chip = 0; chip < 2; chip++)
 {
  VDCWriteFreeTS[chip] = (VDCWriteFreeTS[chip] > timestamp) ? VDCWriteFreeTS[chip] - (timestamp - new_base_timestamp) : new_base_timestamp;
  VDCReadFreeTS[chip] = (VDCReadFreeTS[chip] > timestamp) ? VDCReadFreeTS[chip] - (timestamp - new_base_timestamp) : new_base_timestamp;
 }

 //printf("RTS: %d %d %d %d\n", next_pad_ts, next_timer_ts, next_adpcm_ts, next_king_ts);
}


void PCFX_SetEvent(const int type, const v810_timestamp_t next_timestamp)
{
 //assert(next_timestamp > PCFX_V810.v810_timestamp);

 if(type == PCFX_EVENT_PAD)
  next_pad_ts = next_timestamp;
 else if(type == PCFX_EVENT_TIMER)
  next_timer_ts = next_timestamp;
 else if(type == PCFX_EVENT_ADPCM)
  next_adpcm_ts = next_timestamp;
 else if(type == PCFX_EVENT_KING)
  next_king_ts = next_timestamp;

 if(next_timestamp < PCFX_V810.GetEventNT())
  PCFX_V810.SetEventNT(next_timestamp);
}

int32 MDFN_FASTCALL pcfx_event_handler(const v810_timestamp_t timestamp)
{
     if(timestamp >= next_king_ts)
      next_king_ts = KING_Update(timestamp);

     if(timestamp >= next_pad_ts)
      next_pad_ts = FXINPUT_Update(timestamp);

     if(timestamp >= next_timer_ts)
      next_timer_ts = FXTIMER_Update(timestamp);

     if(timestamp >= next_adpcm_ts)
      next_adpcm_ts = SoundBox_ADPCMUpdate(timestamp);

#if 1
     assert(next_king_ts > timestamp);
     assert(next_pad_ts > timestamp);
     assert(next_timer_ts > timestamp);
     assert(next_adpcm_ts > timestamp);
#endif
     return(CalcNextTS());
}

// Called externally from debug.cpp
void ForceEventUpdates(const uint32 timestamp)
{
 next_king_ts = KING_Update(timestamp);
 next_pad_ts = FXINPUT_Update(timestamp);
 next_timer_ts = FXTIMER_Update(timestamp);
 next_adpcm_ts = SoundBox_ADPCMUpdate(timestamp);

 //printf("Meow: %d\n", CalcNextTS());
 PCFX_V810.SetEventNT(CalcNextTS());

 //printf("FEU: %d %d %d %d\n", next_pad_ts, next_timer_ts, next_adpcm_ts, next_king_ts);
}

// QoQ private build: extra CPU cost of a write to a VDC (HuC6270) data port (0x404/0x504), on top of the stock 2 clocks.
// Setting pcfx.vdc_data_write_clocks, default 0 (stock). 36 matches the black holds before the Disc B title and the
// Disc A intro in a 60 fps real PC-FX capture, but doubles the VS-screen name dissolve (hardware 19 fields, stock 18,
// 36 clocks 34), so the default stays at stock timing.
static uint32 VDCDataWriteExtraClocks = 0;

#include "io-handler.inc"
#include "mem-handler.inc"

typedef struct
{
 int8 tracknum;
 int8 format;
 uint32 lba;
} CDGameEntryTrack;

typedef struct
{
 const char *name;
 const char *name_original;     // Original non-Romanized text.
 const uint32 flags;            // Emulation flags.
 const unsigned int discs;      // Number of discs for this game.
 CDGameEntryTrack tracks[2][100]; // 99 tracks and 1 leadout track
} CDGameEntry;

#define CDGE_FORMAT_AUDIO		0
#define CDGE_FORMAT_DATA		1

#define CDGE_FLAG_ACCURATE_V810         0x01
#define CDGE_FLAG_FXGA			0x02

static uint32 EmuFlags;

static const CDGameEntry GameList[] =
{
 #include "gamedb.inc"
};


static void Emulate(EmulateSpecStruct *espec)
{
 //printf("%d\n", PCFX_V810.v810_timestamp);

 FXINPUT_Frame();

 MDFNMP_ApplyPeriodicCheats();

 if(espec->VideoFormatChanged)
  KING_SetPixelFormat(espec->surface->format); //.Rshift, espec->surface->format.Gshift, espec->surface->format.Bshift);

 if(espec->SoundFormatChanged)
  SoundBox_SetSoundRate(espec->SoundRate);


 KING_StartFrame(fx_vdc_chips, espec);	//espec->surface, &espec->DisplayRect, espec->LineWidths, espec->skip);

 v810_timestamp_t v810_timestamp;
 v810_timestamp = PCFX_V810.Run(pcfx_event_handler);


 PCFX_FixNonEvents();

 // Call before resetting v810_timestamp
 ForceEventUpdates(v810_timestamp);

 //
 // Call KING_EndFrame() before SoundBox_Flush(), otherwise CD-DA audio distortion will occur due to sound data being updated
 // after it was needed instead of before.
 //
 KING_EndFrame(v810_timestamp);

 //
 // new_base_ts is guaranteed to be <= v810_timestamp
 //
 v810_timestamp_t new_base_ts;
 espec->SoundBufSize = SoundBox_Flush(v810_timestamp, &new_base_ts, espec->SoundBuf, espec->SoundBufMaxSize, espec->NeedSoundReverse);
 espec->NeedSoundReverse = false;

 KING_ResetTS(new_base_ts);
 FXTIMER_ResetTS(new_base_ts);
 FXINPUT_ResetTS(new_base_ts);
 SoundBox_ResetTS(new_base_ts);

 // Call this AFTER all the EndFrame/Flush/ResetTS stuff
 RebaseTS(v810_timestamp, new_base_ts);


 // PCFX_LUMA_LOG=1 in the environment prints one line per frame to stderr: frame number and the
 // mean luma of the displayed picture on the video scale (16 black, 235 white).  For measuring
 // black gaps (loads) against console captures with no recording.
 {
  static int luma_log = -1;
  static uint32 luma_frame = 0;

  if(luma_log < 0)
   luma_log = getenv("PCFX_LUMA_LOG") ? 1 : 0;
  if(luma_log && espec->surface && !espec->skip)
  {
   const MDFN_Surface* sf = espec->surface;
   const MDFN_Rect dr = espec->DisplayRect;
   double acc = 0;
   uint64 npix = 0;

   for(int32 y = dr.y; y < dr.y + dr.h; y++)
   {
    const uint32* row = sf->pixels + y * sf->pitchinpix;
    int32 x0 = dr.x, w = dr.w;
    uint64 line = 0;

    if(espec->LineWidths[0] != ~0)
     w = espec->LineWidths[y];
    for(int32 x = x0; x < x0 + w; x++)
    {
     int r, g, b;

     sf->DecodeColor(row[x], r, g, b);
     line += 66 * r + 129 * g + 25 * b;
    }
    if(w > 0)
    {
     acc += (double)line / w;
     npix++;
    }
   }
   fprintf(stderr, "YF %u %.2f\n", luma_frame, npix ? 16.0 + acc / npix / 256.0 : 16.0);
  }
  luma_frame++;
 }
 espec->MasterCycles = v810_timestamp - new_base_ts;

 PCFX_V810.ResetTS(new_base_ts);

 //
 //
 //
 if(BackupSignalDirty)
 {
  BackupSaveDelay = 120;
  BackupSignalDirty = false;
 }
 else if(BackupSaveDelay)
 {
  BackupSaveDelay--;

  if(!BackupSaveDelay)
  {
   //puts("SAVE");
   try
   {
    SaveBackupMemory();
   }
   catch(std::exception &e)
   {
    MDFN_Notify(MDFN_NOTICE_ERROR, _("Error saving save-game memory: %s"), e.what());
    BackupSaveDelay = 60 * 60;	// Try it again in about 60 seconds emulated time(unless more writes occur to the backup memory before then, then the regular delay
				// will be used from that time).
   }
  }
 }
}

static void PCFX_Reset(void)
{
 const uint32 timestamp = PCFX_V810.v810_timestamp;

 //printf("Reset: %d\n", timestamp);

 // Make sure all devices are synched to current timestamp before calling their Reset()/Power()(though devices should already do this sort of thing on their
 // own, but it's not implemented for all of them yet, and even if it was all implemented this is also INSURANCE).
 ForceEventUpdates(timestamp);

 PCFX_Event_Reset();

 RAM_LPA = 0;

 ExBusReset = 0;
 BackupControl = 0;

 Last_VDC_AR[0] = 0;
 Last_VDC_AR[1] = 0;
 VDCWriteFreeTS[0] = 0;
 VDCWriteFreeTS[1] = 0;
 VDCReadFreeTS[0] = 0;
 VDCReadFreeTS[1] = 0;

 memset(RAM, 0x00, RAMSize);

 for(int i = 0; i < 2; i++)
 {
  int32 dummy_ne MDFN_NOWARN_UNUSED;

  dummy_ne = fx_vdc_chips[i]->Reset();
 }

 KING_Reset(timestamp);	// SCSICD_Power() is called from KING_Reset()
 SoundBox_Reset(timestamp);
 RAINBOW_Reset();

 if(WantHuC6273)
  HuC6273_Reset();

 PCFXIRQ_Reset();
 FXTIMER_Reset();
 PCFX_V810.Reset();

 // Force device updates so we can get new next event timestamp values.
 ForceEventUpdates(timestamp);
}

static void PCFX_Power(void)
{
 PCFX_Reset();
}

#ifdef WANT_DEBUGGER

static uint8 GAS_SectorCache[2048];
static int32 GAS_SectorCacheWhich = -1;	// disc num is |'d in after << 24

static void PCFXDBG_GetAddressSpaceBytes(const char *name, uint32 Address, uint32 Length, uint8 *Buffer)
{
 int32 ws = 0;

 if(!strcmp(name, "cpu"))
 {
  while(Length--)
  {
   Address &= 0xFFFFFFFF;
   *Buffer = mem_rbyte(ws, Address);
   Address++;
   Buffer++;
  }
 }
 else if(!strcmp(name, "ram"))
 {
  while(Length--)
  {
   Address &= (RAMSize - 1);
   *Buffer = RAM[Address];
   Address++;
   Buffer++;
  }
 }
 else if(!strcmp(name, "backup"))
 {
  while(Length--)
  {
   Address &= (BackupSize -1);
   *Buffer = BackupRAM[Address];
   Address++;
   Buffer++;
  }  
 }
 else if(!strcmp(name, "exbackup"))
 {
  while(Length--)
  {
   Address &= (ExBackupSize -1);
   *Buffer = ExBackupRAM[Address];
   Address++;
   Buffer++;
  }
 }
 else if(!strcmp(name, "bios"))
 {
  while(Length--)
  {
   Address &= 1024 * 1024 - 1;
   *Buffer = BIOSROM[Address];
   Address++;
   Buffer++;
  }
 }
 else if(!strncmp(name, "track", strlen("track")))
 {
  int disc = 0, track = 0, sector_base = 0;
  
  trio_sscanf(name, "track%d-%d-%d", &disc, &track, &sector_base);

  while(Length--)
  {
   int32 sector = (Address / 2048) + sector_base;
   int32 sector_offset = Address % 2048;

   if((sector | (disc << 24)) != GAS_SectorCacheWhich)
   {
    if(!(*cdifs)[disc]->ReadSectors(GAS_SectorCache, sector, 1))
     memset(GAS_SectorCache, 0, 2048);

    GAS_SectorCacheWhich = sector | (disc << 24);
   }

   *Buffer = GAS_SectorCache[sector_offset];

   Address++;
   Buffer++;
  }
 }
}

static void PCFXDBG_PutAddressSpaceBytes(const char *name, uint32 Address, uint32 Length, uint32 Granularity, bool hl, const uint8 *Buffer)
{
 if(!strcmp(name, "cpu"))
 {
  while(Length--)
  {
   Address &= 0xFFFFFFFF;
   if(Address >= 0xFFF00000 && Address <= 0xFFFFFFFF)
   {
    BIOSROM[Address & 0xFFFFF] = *Buffer;
   }
   else if(Address <= (RAMSize-1))
   {
    RAM[Address & (RAMSize-1)] = *Buffer;
   }
   else if(Address >= 0xE0000000 && Address <= 0xE7FFFFFF)
   {
    if(!(Address & 1))
    {
     BackupSignalDirty |= (BackupRAM[(Address & ((ExBackupSize << 1) -1)) >> 1] != *Buffer);
     BackupRAM[(Address & ((ExBackupSize << 1) -1)) >> 1] = *Buffer;
    }
   }
   else if(Address >= 0xE8000000 && Address <= 0xE9FFFFFF)
   {
    if(!(Address & 1))
    {
     BackupSignalDirty |= (ExBackupRAM[(Address & ((ExBackupSize << 1) -1) ) >> 1] != *Buffer);
     ExBackupRAM[(Address & ((ExBackupSize << 1) -1)) >> 1] = *Buffer;
    }
   }
   Address++;
   Buffer++;
  }
 }
 else if(!strcmp(name, "ram"))
 {
  while(Length--)
  {
   Address &= (RAMSize - 1);
   RAM[Address] = *Buffer;
   Address++;
   Buffer++;
  }
 }
 else if(!strcmp(name, "backup"))
 {
  while(Length--)
  {
   Address &= (BackupSize -1);
   BackupSignalDirty |= (BackupRAM[Address] != *Buffer);
   BackupRAM[Address] = *Buffer;
   Address++;
   Buffer++;
  }  
 }
 else if(!strcmp(name, "exbackup"))
 {
  while(Length--)
  {
   Address &= (ExBackupSize -1);
   BackupSignalDirty |= (ExBackupRAM[Address] != *Buffer);
   ExBackupRAM[Address] = *Buffer;
   Address++;
   Buffer++;
  }
 }

 else if(!strcmp(name, "bios"))
 {
  while(Length--)
  {
   Address &= 1024 * 1024 - 1;
   BIOSROM[Address] = *Buffer;
   Address++;
   Buffer++;
  }
 }

}
#endif

static void VDCA_IRQHook(bool asserted)
{
 PCFXIRQ_Assert(PCFXIRQ_SOURCE_VDCA, asserted);
}

static void VDCB_IRQHook(bool asserted)
{
 PCFXIRQ_Assert(PCFXIRQ_SOURCE_VDCB, asserted);
}

static MDFN_COLD void Cleanup(void)
{
 for(int i = 0; i < 2; i++)
 {
  if(fx_vdc_chips[i])
  {
   delete fx_vdc_chips[i];
   fx_vdc_chips[i] = NULL;
  }
 }

 RAINBOW_Close();
 KING_Close();
 SoundBox_Kill();
 PCFX_V810.Kill();

 // The allocated memory RAM and BIOSROM is free'd in V810_Kill()
 RAM = NULL;
 BIOSROM = NULL;
}

static MDFN_COLD void LoadCommon(std::vector<CDInterface*> *CDInterfaces)
{
 V810_Emu_Mode cpu_mode;

 #ifdef WANT_DEBUGGER
 PCFXDBG_Init();
 #endif

 cpu_mode = (V810_Emu_Mode)MDFN_GetSettingI("pcfx.cpu_emulation");
 if(cpu_mode == _V810_EMU_MODE_COUNT)
 {
  cpu_mode = (EmuFlags & CDGE_FLAG_ACCURATE_V810) ? V810_EMU_MODE_ACCURATE : V810_EMU_MODE_FAST;
 }

 if(EmuFlags & CDGE_FLAG_FXGA)
 {
  //WantHuC6273 = true;
 }

 MDFN_printf(_("V810 Emulation Mode: %s\n"), (cpu_mode == V810_EMU_MODE_ACCURATE) ? _("Accurate") : _("Fast"));
 PCFX_V810.Init(cpu_mode, false);
 PCFX_V810.SetFlagUseStall(MDFN_GetSettingB("pcfx.v810_flag_stall"));
 KING_SetKRAMWriteExtraClocks(MDFN_GetSettingUI("pcfx.kram_write_clocks"));
 KING_SetIOExtraClocks(MDFN_GetSettingUI("pcfx.king_io_clocks"));
 KING_SetKRAMCostModel(MDFN_GetSettingUI("pcfx.kram_cost_model"));
 KING_SetKBusArbitration(MDFN_GetSettingB("pcfx.kbus_arbitration"), MDFN_GetSettingUI("pcfx.kbus_wait_clocks"));
 KING_SetPlaneTableStrict(MDFN_GetSettingB("pcfx.king_plane_table"));
 VDCDataWriteExtraClocks = MDFN_GetSettingUI("pcfx.vdc_data_write_clocks");
 RAMWaitClocks = MDFN_GetSettingUI("pcfx.ram_wait_clocks");
 RAMRowClocks = MDFN_GetSettingUI("pcfx.ram_row_clocks");
 ROMWaitClocks = MDFN_GetSettingUI("pcfx.rom_wait_clocks");
 VCEReadExtraClocks = MDFN_GetSettingUI("pcfx.vce_read_clocks");
 VDCWritePace = MDFN_GetSettingUI("pcfx.vdc_write_pace");
 VDCReadPace = MDFN_GetSettingUI("pcfx.vdc_read_pace");
 PCFX_V810.MulDivExtraClocks = MDFN_GetSettingUI("pcfx.muldiv_extra_clocks");
 PCFX_V810.FPUOperandTiming = MDFN_GetSettingB("pcfx.fpu_operand_timing");
 PCFX_V810.BitStringTiming = MDFN_GetSettingB("pcfx.movbsu_timing");
 PCFX_V810.IRQEntryExtraClocks = MDFN_GetSettingUI("pcfx.irq_entry_clocks");
 KING_SetResetIRQ(MDFN_GetSettingB("pcfx.king_rst_irq"));
 KING_SetFieldFlagBlanking(MDFN_GetSettingB("pcfx.field_flag_blanking"));
 KING_SetInterlaceOdd262(MDFN_GetSettingB("pcfx.interlace_odd_262"));

 uint32 RAM_Map_Addresses[1] = { 0x00000000 };
 uint32 BIOSROM_Map_Addresses[1] = { 0xFFF00000 };

 BIOSROM = PCFX_V810.SetFastMap(BIOSROM_Map_Addresses, 0x00100000, 1, _("BIOS ROM"));

 {
  std::string biospath = MDFN_MakeFName(MDFNMKF_FIRMWARE, 0, MDFN_GetSettingS("pcfx.bios"));
  static const std::vector<FileExtensionSpecStruct> KnownBIOSExtensions =
  {
   { ".rom", 0, "" },
  };
  MDFNFILE BIOSFile(&NVFS, biospath, KnownBIOSExtensions, "BIOS");

  if(BIOSFile.size() != 1024 * 1024)
   throw MDFN_Error(0, _("BIOS ROM file is incorrect size.\n"));

  BIOSFile.read(BIOSROM, 1024 * 1024);
  BIOSFile.Close();
 }

 {
  std::string fxscsi_path = MDFN_GetSettingS("pcfx.fxscsi");	// For developers only, so don't make it convenient.

  if(fxscsi_path != "0" && fxscsi_path != "" && fxscsi_path != "none")
  {
   FileStream FXSCSIFile(fxscsi_path, FileStream::MODE_READ);
   uint32 FXSCSI_Map_Addresses[1] = { 0x80780000 };

   FXSCSIROM = PCFX_V810.SetFastMap(FXSCSI_Map_Addresses, 0x0080000, 1, _("FX-SCSI ROM"));

   FXSCSIFile.read(FXSCSIROM, 1024 * 512);
  }
 }

 // Initialize memory before allocating debug windows
 //
 MDFNMP_Init(1024 * 1024, ((uint64)1 << 32) / (1024 * 1024));

   int64 SizeMBytes = MDFN_GetSettingI("pcfx.main_memory_size_mbytes");
   switch (SizeMBytes) {
      case 2:
         RAMSizeBits = 21;
         break;
      case 4:
         RAMSizeBits = 22;
         break;
      case 8:
         RAMSizeBits = 23;
         break;
      default:
         throw MDFN_Error(0, _("Error in mednafen.cfg file: 'pcfx.main_memory_size_mbytes' (%ld) must be one of: 2, 4, 8"), SizeMBytes);
   }
   RAMSize = SizeMBytes * 1024 * 1024;

 RAM = PCFX_V810.SetFastMap(RAM_Map_Addresses, RAMSize, 1, _("RAM"));

 MDFNMP_AddRAM(RAMSize, 0x00000000, RAM);


 BackupSignalDirty = false;
 BackupSaveDelay = 0;

 BRAMDisabled = MDFN_GetSettingB("pcfx.disable_bram");

 if(BRAMDisabled)
  MDFN_printf(_("Warning: BRAM is disabled per pcfx.disable_bram setting.  This is simulating a malfunction.\n"));

 if(!BRAMDisabled)
 {
  // Initialize backup RAM
  memset(BackupRAM, 0, sizeof(BackupRAM));
  memset(ExBackupRAM, 0, sizeof(ExBackupRAM));

 // These constructs were used to automatically format memory of fixed sizes
 // They include definitions of those fixed sizes, and are not useful for automatically
 // formatting backup memory of variable sizes. For this reason, they have been disabled and
 // the user is requested to format their memory through the use of the BIOS functionality.
 //
 // static const uint8 BRInit00[] = { 0x24, 0x8A, 0xDF, 0x50, 0x43, 0x46, 0x58, 0x53, 0x72, 0x61, 0x6D, 0x80,
 //                                  0x00, 0x01, 0x01, 0x00, 0x01, 0x40, 0x00, 0x00, 0x01, 0xF9, 0x03, 0x00,
 //                                  0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00
 //                                 };
 // static const uint8 BRInit80[] = { 0xF9, 0xFF, 0xFF };
 //
 // memcpy(BackupRAM + 0x00, BRInit00, sizeof(BRInit00));
 // memcpy(BackupRAM + 0x80, BRInit80, sizeof(BRInit80));


  //static const uint8 ExBRInit00[] = { 0x24, 0x8A, 0xDF, 0x50, 0x43, 0x46, 0x58, 0x43, 0x61, 0x72, 0x64, 0x80,
  //                                   0x00, 0x01, 0x01, 0x00, 0x01, 0xFC, 0x00, 0x00, 0x04, 0xF9, 0x0C, 0x00,
  //                                   0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00
  //                                };
  //static const uint8 ExBRInit80[] = { 0xF9, 0xFF, 0xFF };
  //
  // Do NOT pre-initialize external memory
  // this should be formatted through the use of the BIOS ROM
  //
  //memcpy(ExBackupRAM + 0x00, ExBRInit00, sizeof(ExBRInit00));
  //memcpy(ExBackupRAM + 0x80, ExBRInit80, sizeof(ExBRInit80));

  try
  {
   int64 SizeKBytes = MDFN_GetSettingI("pcfx.internal_bram_size_kbytes");
   switch (SizeKBytes) {
      case 32:
         BackupSizeBits = 15;
	 break;
      case 64:
         BackupSizeBits = 16;
	 break;
      case 128:
         BackupSizeBits = 17;
	 break;
      default:
         throw MDFN_Error(0, _("Error in mednafen.cfg file: 'pcfx.internal_bram_size_kbytes' (%ld) must be one of: 32, 64, 128"), SizeKBytes);
   }

   BackupSize = SizeKBytes * 1024;

   std::string save_path = MDFN_MakeFName(MDFNMKF_SAV, 0, "sav");
   GZFileStream savefp(save_path, GZFileStream::MODE::READ);
   const uint64 fp_size_tmp = savefp.size();

   if(fp_size_tmp != BackupSize)
    throw MDFN_Error(0, _("Save game memory file \"%s\" is an incorrect size(%llu bytes).  The correct size is %llu bytes."), MDFN_strhumesc(save_path).c_str(), (unsigned long long)fp_size_tmp, (unsigned long long)BackupSize);

   savefp.read(BackupRAM, BackupSize);
  }
  catch(MDFN_Error &e)
  {
   if(e.GetErrno() != ENOENT)
    throw;
  }

//
  try
  {
   int64 ExSizeKBytes = MDFN_GetSettingI("pcfx.external_bram_size_kbytes");
   switch (ExSizeKBytes) {
      case 128:
         ExBackupSizeBits = 17;
	 break;
      case 256:
         ExBackupSizeBits = 18;
	 break;
      case 512:
         ExBackupSizeBits = 19;
	 break;
      case 1024:
         ExBackupSizeBits = 20;
	 break;
      case 2048:
         ExBackupSizeBits = 21;
	 break;
      case 4096:
         ExBackupSizeBits = 22;
	 break;
      case 8192:
         ExBackupSizeBits = 23;
	 break;
      default:
         throw MDFN_Error(0, _("Error in mednafen.cfg file: 'pcfx.external_bram_size_kbytes' (%ld) must be one of: 128, 256, 512, 1024, 2048, 4096, 8192"), ExSizeKBytes);
   }
   
   ExBackupSize = ExSizeKBytes * 1024;

   std::string ext_save_path = MDFN_MakeFName(MDFNMKF_FIXEDSAV, 0, MDFN_GetSettingS("pcfx.external_bram_file"));
   GZFileStream esavefp(ext_save_path, GZFileStream::MODE::READ);
   const uint64 efp_size_tmp = esavefp.size();

   if(efp_size_tmp != ExBackupSize)
    throw MDFN_Error(0, _("External save game memory file \"%s\" is an incorrect size(%llu bytes).  The correct size is %llu bytes."), MDFN_strhumesc(ext_save_path).c_str(), (unsigned long long)efp_size_tmp, (unsigned long long)ExBackupSize);
   esavefp.read(ExBackupRAM, ExBackupSize);
//
  }
  catch(MDFN_Error &e)
  {
   if(e.GetErrno() != ENOENT)
    throw;
  }
 }
 #ifdef WANT_DEBUGGER
 ASpace_Add(PCFXDBG_GetAddressSpaceBytes, PCFXDBG_PutAddressSpaceBytes, "cpu", "CPU Physical", 32);
 ASpace_Add(PCFXDBG_GetAddressSpaceBytes, PCFXDBG_PutAddressSpaceBytes, "ram", "RAM", RAMSizeBits);
 ASpace_Add(PCFXDBG_GetAddressSpaceBytes, PCFXDBG_PutAddressSpaceBytes, "backup", "Internal Backup Memory", BackupSizeBits);
 ASpace_Add(PCFXDBG_GetAddressSpaceBytes, PCFXDBG_PutAddressSpaceBytes, "exbackup", "External Backup Memory", ExBackupSizeBits);
 ASpace_Add(PCFXDBG_GetAddressSpaceBytes, PCFXDBG_PutAddressSpaceBytes, "bios", "BIOS ROM", 20);
 #endif

 for(int i = 0; i < 2; i++)
 {
  fx_vdc_chips[i] = new VDC();
  fx_vdc_chips[i]->SetUnlimitedSprites(MDFN_GetSettingB("pcfx.nospritelimit"));
  fx_vdc_chips[i]->SetSMSpriteLimits(MDFN_GetSettingB("pcfx.vdc_sm_sprite_limit"));
  fx_vdc_chips[i]->SetSATDMAClocks(MDFN_GetSettingUI("pcfx.satb_dma_clocks"));
  fx_vdc_chips[i]->SetVRAMSize(65536);
  fx_vdc_chips[i]->SetWSHook(NULL);
  fx_vdc_chips[i]->SetIRQHook(i ? VDCB_IRQHook : VDCA_IRQHook);

  //fx_vdc_chips[0] = FXVDC_Init(PCFXIRQ_SOURCE_VDCA, MDFN_GetSettingB("pcfx.nospritelimit"));
  //fx_vdc_chips[1] = FXVDC_Init(PCFXIRQ_SOURCE_VDCB, MDFN_GetSettingB("pcfx.nospritelimit"));
 }

 RAINBOW_Init(MDFN_GetSettingB("pcfx.rainbow.chromaip"));
 SoundBox_Init(MDFN_GetSettingB("pcfx.adpcm.emulate_buggy_codec"), MDFN_GetSettingB("pcfx.adpcm.suppress_channel_reset_clicks"));
 FXINPUT_Init();
 FXTIMER_Init();

 if(WantHuC6273)
  HuC6273_Init();

 KING_Init();

 SCSICD_SetDisc(true, NULL, true);

 #ifdef WANT_DEBUGGER
 for(unsigned disc = 0; disc < CDInterfaces->size(); disc++)
 {
  CDUtility::TOC toc;

  (*CDInterfaces)[disc]->ReadTOC(&toc);

  for(int32 track = toc.first_track; track <= toc.last_track; track++)
  {
   if(toc.tracks[track].control & 0x4)
   {
    char tmpn[256], tmpln[256];
    uint32 sectors;

    trio_snprintf(tmpn, 256, "track%d-%d-%d", disc, track, toc.tracks[track].lba);
    trio_snprintf(tmpln, 256, "CD - Disc %d/%d - Track %d/%d", disc + 1, (int)CDInterfaces->size(), track, toc.last_track - toc.first_track + 1);

    sectors = toc.tracks[(track == toc.last_track) ? 100 : track + 1].lba - toc.tracks[track].lba;
    ASpace_Add(PCFXDBG_GetAddressSpaceBytes, PCFXDBG_PutAddressSpaceBytes, tmpn, tmpln, 0, sectors * 2048);
   }
  }
 }
 #endif


 MDFNGameInfo->fps = (uint32)((double)7159090.90909090 / 455 / 263 * 65536 * 256);

 MDFNGameInfo->nominal_height = MDFN_GetSettingUI("pcfx.slend") - MDFN_GetSettingUI("pcfx.slstart") + 1;

 // Emulation raw framebuffer image should always be of 256 width when the pcfx.high_dotclock_width setting is set to "256",
 // but it could be either 256 or 341 when the setting is set to "341", so stay with 1024 in that case so we won't have
 // a messed up aspect ratio in our recorded QuickTime movies.
 MDFNGameInfo->lcm_width = (MDFN_GetSettingUI("pcfx.high_dotclock_width") == 256) ? 256 : 1024;
 MDFNGameInfo->lcm_height = MDFNGameInfo->nominal_height;


 // Default to 16-bit bus.
 for(int i = 0; i < 256; i++)
 {
  PCFX_V810.SetMemReadBus32(i, false);
  PCFX_V810.SetMemWriteBus32(i, false);
 }

 // 16MiB RAM area.
 PCFX_V810.SetMemReadBus32(0, true);
 PCFX_V810.SetMemWriteBus32(0, true);

 // Bitstring read range
 for(int i = 0xA0; i <= 0xAF; i++)
 {
  PCFX_V810.SetMemReadBus32(i, false);       // Reads to the read range are 16-bit, and
  PCFX_V810.SetMemWriteBus32(i, true);       // writes are 32-bit.
 }

 // Bitstring write range
 for(int i = 0xB0; i <= 0xBF; i++)
 {
  PCFX_V810.SetMemReadBus32(i, true);	// Reads to the write range are 32-bit,
  PCFX_V810.SetMemWriteBus32(i, false);	// but writes are 16-bit!
 }

 // BIOS area
 for(int i = 0xF0; i <= 0xFF; i++)
 {
  PCFX_V810.SetMemReadBus32(i, false);
  PCFX_V810.SetMemWriteBus32(i, false);
 }

 PCFX_V810.SetMemReadHandlers(mem_rbyte, mem_rhword, mem_rword);
 PCFX_V810.SetMemWriteHandlers(mem_wbyte, mem_whword, mem_wword);

 PCFX_V810.SetIOReadHandlers(port_rbyte, port_rhword, NULL);
 PCFX_V810.SetIOWriteHandlers(port_wbyte, port_whword, NULL);
}

static void DoMD5CDVoodoo(std::vector<CDInterface*> *CDInterfaces)
{
 const CDGameEntry *found_entry = NULL;
 CDUtility::TOC toc;

 #if 0
 puts("{");
 puts(" ,");
 puts(" ,");
 puts(" 0,");
 puts(" 1,");
 puts(" {");
 puts("  {");

 for(int i = CDIF_GetFirstTrack(); i <= CDIF_GetLastTrack(); i++)
 {
  CDIF_Track_Format tf;

  CDIF_GetTrackFormat(i, tf);
  
  printf("   { %d, %s, %d },\n", i, (tf == CDIF_FORMAT_AUDIO) ? "CDIF_FORMAT_AUDIO" : "CDIF_FORMAT_MODE1", CDIF_GetTrackStartPositionLBA(i));
 }
 printf("   { -1, (CDIF_Track_Format)-1, %d },\n", CDIF_GetSectorCountLBA());
 puts("  }");
 puts(" }");
 puts("},");
 //exit(1);
 #endif

 for(unsigned if_disc = 0; if_disc < CDInterfaces->size(); if_disc++)
 {
  (*CDInterfaces)[if_disc]->ReadTOC(&toc);

  if(toc.first_track == 1)
  {
   for(unsigned int g = 0; g < sizeof(GameList) / sizeof(CDGameEntry); g++)
   {
    const CDGameEntry *entry = &GameList[g];

    assert(entry->discs == 1 || entry->discs == 2);

    for(unsigned int disc = 0; disc < entry->discs; disc++)
    {
     const CDGameEntryTrack *et = entry->tracks[disc];
     bool GameFound = true;

     while(et->tracknum != -1 && GameFound)
     {
      assert(et->tracknum > 0 && et->tracknum < 100);

      if(toc.tracks[et->tracknum].lba != et->lba)
       GameFound = false;

      if( ((et->format == CDGE_FORMAT_DATA) ? 0x4 : 0x0) != (toc.tracks[et->tracknum].control & 0x4))
       GameFound = false;

      et++;
     }

     if(et->tracknum == -1)
     {
      if((et - 1)->tracknum != toc.last_track)
       GameFound = false;
 
      if(et->lba != toc.tracks[100].lba)
       GameFound = false;
     }

     if(GameFound)
     {
      found_entry = entry;
      goto FoundIt;
     }
    } // End disc count loop
   }
  }

  FoundIt: ;

  if(found_entry)
  {
   EmuFlags = found_entry->flags;
   //printf("%s\n", found_entry->name);
   MDFNGameInfo->name = std::string(found_entry->name);
   break;
  }
 } // end: for(unsigned if_disc = 0; if_disc < CDInterfaces->size(); if_disc++)

 MDFN_printf(_("CD Layout MD5:   0x%s\n"), md5_context::asciistr(MDFNGameInfo->MD5, 0).c_str());
}

// PC-FX BIOS will look at all data tracks(not just the first one), in contrast to the PCE CD BIOS, which only looks
// at the first data track.
static bool TestMagicCD(std::vector<CDInterface*> *CDInterfaces)
{
 CDInterface* cdiface = (*CDInterfaces)[0];
 CDUtility::TOC toc;
 uint8 sector_buffer[2048];

 memset(sector_buffer, 0, sizeof(sector_buffer));

 cdiface->ReadTOC(&toc);

 for(int32 track = toc.first_track; track <= toc.last_track; track++)
 {
  if(toc.tracks[track].control & 0x4)
  {
   int m = cdiface->ReadSectors(sector_buffer, toc.tracks[track].lba, 1);

   if(m == 0x1 && !strncmp("PC-FX:Hu_CD-ROM", (char*)sector_buffer, strlen("PC-FX:Hu_CD-ROM")))
    return true;
   else if((m == 0x1 || m == 0x2) && !strncmp((char *)sector_buffer + 64, "PPPPHHHHOOOOTTTTOOOO____CCCCDDDD", 32))
    return true;
  }
 }
 return false;
}

static MDFN_COLD void LoadCD(std::vector<CDInterface*> *CDInterfaces)
{
 try
 {
  EmuFlags = 0;

  cdifs = CDInterfaces;

  DoMD5CDVoodoo(CDInterfaces);

  LoadCommon(CDInterfaces);

  MDFN_printf(_("Emulated CD-ROM drive speed: %ux\n"), (unsigned int)MDFN_GetSettingUI("pcfx.cdspeed"));

  PCFX_Power();
 }
 catch(...)
 {
  Cleanup();
  throw;
 }
}

static void SetMedia(uint32 drive_idx, uint32 state_idx, uint32 media_idx, uint32 orientation_idx)
{
 const RMD_Layout* rmd = MDFNGameInfo->RMD;
 const RMD_Drive* rd = &rmd->Drives[drive_idx];
 const RMD_State* rs = &rd->PossibleStates[state_idx];

 if(rs->MediaPresent && rs->MediaUsable)
 {
  SCSICD_SetDisc(false, (*cdifs)[media_idx]);
 }
 else
 {
  SCSICD_SetDisc(rs->MediaCanChange, NULL);
 }
}

static void SaveBackupMemory(void)
{
 if(!BRAMDisabled)
 {
  FileStream fp(MDFN_MakeFName(MDFNMKF_SAV, 0, "sav"), FileStream::MODE_WRITE_INPLACE);
  fp.write(BackupRAM, BackupSize);
  fp.close();

  FileStream fp_e(MDFN_MakeFName(MDFNMKF_FIXEDSAV, 0, MDFN_GetSettingS("pcfx.external_bram_file")), FileStream::MODE_WRITE_INPLACE);
  fp_e.write(ExBackupRAM, ExBackupSize);
  fp_e.truncate(fp_e.tell());
  fp_e.close();
 }
}

static MDFN_COLD void CloseGame(void)
{
 try
 {
  SaveBackupMemory();
 }
 catch(std::exception &e)
 {
  MDFN_Notify(MDFN_NOTICE_ERROR, _("Error saving save-game memory: %s"), e.what());
 }

 Cleanup();
}

static void DoSimpleCommand(int cmd)
{
 switch(cmd)
 {
  case MDFN_MSC_RESET: PCFX_Reset(); break;
  case MDFN_MSC_POWER: PCFX_Power(); break;
 }
}

static void StateAction(StateMem *sm, const unsigned load, const bool data_only)
{
 const v810_timestamp_t timestamp = PCFX_V810.v810_timestamp;

 SFORMAT StateRegs[] =
 {
  SFPTR8(RAM, RAMSize),
  SFVAR(Last_VDC_AR),
  SFVAR(RAM_LPA),
  SFVAR(BackupControl),
  SFVAR(ExBusReset),
  SFPTR8(BackupRAM, BRAMDisabled ? 0 : BackupSize, SFORMAT::FORM::NVMEM),
  SFPTR8(ExBackupRAM, BRAMDisabled ? 0 : ExBackupSize, SFORMAT::FORM::NVMEM),

  SFEND
 };

 MDFNSS_StateAction(sm, load, data_only, StateRegs, "MAIN");

 if(load)
 {
  // Not saved: the HuC6270 write and read paces start clear after a state load (at most one access's difference).
  VDCWriteFreeTS[0] = 0;
  VDCWriteFreeTS[1] = 0;
  VDCReadFreeTS[0] = 0;
  VDCReadFreeTS[1] = 0;
 }

 for(int i = 0; i < 2; i++)
  fx_vdc_chips[i]->StateAction(sm, load, data_only, i ? "VDC1" : "VDC0");

 FXINPUT_StateAction(sm, load, data_only);
 PCFXIRQ_StateAction(sm, load, data_only);
 KING_StateAction(sm, load, data_only);
 PCFX_V810.StateAction(sm, load, data_only);
 FXTIMER_StateAction(sm, load, data_only);
 SoundBox_StateAction(sm, load, data_only);
 SCSICD_StateAction(sm, load, data_only, "CDRM");
 RAINBOW_StateAction(sm, load, data_only);

 if(load)
 {
  //
  // Rather than bothering to store next event timestamp deltas in save states, we'll just recalculate next event times on save state load as a side effect
  // of this call.
  //
  ForceEventUpdates(timestamp);

  if(!BRAMDisabled)
   BackupSignalDirty = true;
 }

 //printf("0x%08x, %d %d %d %d\n", load, next_pad_ts, next_timer_ts, next_adpcm_ts, next_king_ts);
}

static const MDFNSetting_EnumList V810Mode_List[] =
{
 { "fast", (int)V810_EMU_MODE_FAST, gettext_noop("Fast Mode"), gettext_noop("Fast mode trades timing accuracy, cache emulation, and executing from hardware registers and RAM not intended for code use for performance.")},
 { "accurate", (int)V810_EMU_MODE_ACCURATE, gettext_noop("Accurate Mode"), gettext_noop("Increased timing accuracy, though not perfect, along with cache emulation, at the cost of decreased performance.  Additionally, even the pipeline isn't correctly and fully emulated in this mode.") },
 { "auto", (int)_V810_EMU_MODE_COUNT, gettext_noop("Auto Mode"), gettext_noop("Selects \"fast\" or \"accurate\" automatically based on an internal database.  If the CD image is not recognized, defaults to \"fast\".") },
 { NULL, 0 },
};


static const MDFNSetting_EnumList HDCWidthList[] =
{
 { "256", 256,	"256 pixels", gettext_noop("This value will cause heavy pixel distortion.") },
 { "341", 341,	"341 pixels", gettext_noop("This value will cause moderate pixel distortion.") },
 { "1024", 1024, "1024 pixels", gettext_noop("This value will cause no pixel distortion as long as interpolation is enabled on the video output device and the resolution is sufficiently high, but it will use a lot of CPU time.") },
 { NULL, 0 },
};

static const MDFNSetting_EnumList NTSCModeList[] =
{
 { "off",        0, gettext_noop("Disabled"), gettext_noop("Raw 256-wide output, no filtering.") },
 { "svideo",     1, gettext_noop("S-Video"), gettext_noop("Colour bleed without composite artifacts.") },
 { "composite",  2, gettext_noop("Composite"), gettext_noop("Colour bleed plus dot crawl and artifacts.") },
 { "rgb",        3, gettext_noop("RGB"), gettext_noop("Crisp; minimal artifacts.") },
 { "monochrome", 4, gettext_noop("Monochrome"), gettext_noop("Desaturated with artifacts.") },
 { NULL, 0 },
};

static const MDFNSetting PCFXSettings[] =
{
  { "pcfx.input.port1.multitap", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Enable multitap on PC-FX port 1."), gettext_noop("EXPERIMENTAL emulation of the unreleased multitap.  Enables ports 3 4 5."), MDFNST_BOOL, "0", NULL, NULL },
  { "pcfx.input.port2.multitap", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Enable multitap on PC-FX port 2."), gettext_noop("EXPERIMENTAL emulation of the unreleased multitap.  Enables ports 6 7 8."), MDFNST_BOOL, "0", NULL, NULL },


  { "pcfx.mouse_sensitivity", MDFNSF_NOFLAGS, gettext_noop("Mouse sensitivity."), NULL, MDFNST_FLOAT, "1.25", NULL, NULL },
  { "pcfx.disable_softreset", MDFNSF_NOFLAGS, gettext_noop("When RUN+SEL are pressed simultaneously, disable both buttons temporarily."), NULL, MDFNST_BOOL, "0", NULL, NULL, NULL, FXINPUT_SettingChanged },

  { "pcfx.cpu_emulation", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CPU emulation mode."), NULL, MDFNST_ENUM, "auto", NULL, NULL, NULL, NULL, V810Mode_List },
  { "pcfx.v810_flag_stall", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Emulate the V810 flag-use pipeline stall."), gettext_noop("Adds the 2-clock stall real hardware takes when a conditional branch, SETF or STSR PSW immediately follows an instruction that sets the condition flags (measured by David Shadoff). 0 restores stock Mednafen CPU timing."), MDFNST_BOOL, "1" },
  { "pcfx.bios", MDFNSF_EMU_STATE | MDFNSF_CAT_PATH, gettext_noop("Path to the ROM BIOS"), NULL, MDFNST_STRING, "pcfx.rom" },
  { "pcfx.fxscsi", MDFNSF_EMU_STATE | MDFNSF_CAT_PATH, gettext_noop("Path to the FX-SCSI ROM"), gettext_noop("Intended for developers only."), MDFNST_STRING, "0" },
  { "pcfx.disable_bram", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Disable internal and external BRAM."), gettext_noop("It is intended for viewing games' error screens that may be different from simple BRAM full and uninitialized BRAM error screens, though it can cause the game to crash outright."), MDFNST_BOOL, "0" },
  { "pcfx.external_bram_file", MDFNSF_EMU_STATE | MDFNSF_CAT_PATH, gettext_noop("Path to external Backup Memory file (i.e. FX-BMP cartridge)."), NULL, MDFNST_STRING, "pcfx_fx-bmp.sav" },
  { "pcfx.internal_bram_size_kbytes", MDFNSF_EMU_STATE | MDFNSF_CAT_PATH, gettext_noop("Size of internal Backup memory file, in kilobytes. Intended for developers only."), NULL, MDFNST_UINT, "32", "32", "128" },
  { "pcfx.external_bram_size_kbytes", MDFNSF_EMU_STATE | MDFNSF_CAT_PATH, gettext_noop("Size of external Backup memory file, in kilobytes (i.e. FX-BMP cartridge)."), NULL, MDFNST_UINT, "128", "128", "8192" },
  { "pcfx.main_memory_size_mbytes", MDFNSF_EMU_STATE | MDFNSF_CAT_PATH, gettext_noop("Size of main memory, in megabytes (original console was 2)."), NULL, MDFNST_UINT, "2", "2", "8" },
  { "pcfx.cd_seek_model", MDFNSF_NOFLAGS, gettext_noop("Simulated CD seek latency model."), gettext_noop("1: seek times measured on a real PC-FX (diagnostic disc D1, tests 02 to 05, read from a 60 fps capture at 720x480 of the console's video output, 2026-11-27). 0: the PC Engine CD seek curve scaled by pcfx.cd_seek_scale, pcfx.cd_seek_floor_scale and pcfx.cd_seek_scale_back, whose defaults are the fit of 2026-11-03 to load gaps in a console capture of Queen of Queens."), MDFNST_UINT, "1", "0", "1" },
  { "pcfx.cd_seek_scale", MDFNSF_NOFLAGS, gettext_noop("Scale factor for simulated CD seek latency, forward seeks (pcfx.cd_seek_model 0)."), gettext_noop("Scales the head-travel delay for reads ahead of the current head position. 0 disables the delay; 1.0 is the full PC Engine seek curve, which was not measured on a PC-FX. 0.35 is calibrated against load gaps in a real PC-FX capture of Queen of Queens."), MDFNST_FLOAT, "0.35", "0.0", "2.0" },
  { "pcfx.cd_seek_floor_scale", MDFNSF_NOFLAGS, gettext_noop("Scale for the floor of the simulated CD seek latency, forward seeks (pcfx.cd_seek_model 0)."), gettext_noop("The seek curve's value for a same-spot read is scaled by this and the travel above it by pcfx.cd_seek_scale. Negative: pcfx.cd_seek_scale is used for both."), MDFNST_FLOAT, "-1", "-1", "10" },
  { "pcfx.cd_seek_scale_back", MDFNSF_NOFLAGS, gettext_noop("Scale factor for simulated CD seek latency, backward seeks (pcfx.cd_seek_model 0)."), gettext_noop("Scales the head-travel delay for reads behind the current head position. 0.69 is calibrated against load gaps in a real PC-FX capture of Queen of Queens."), MDFNST_FLOAT, "0.69", "0.0", "2.0" },
  { "pcfx.cd_reset_ms", MDFNSF_NOFLAGS, gettext_noop("Time in milliseconds after a CD drive reset before the drive delivers data."), gettext_noop("1920 is calibrated against load gaps in a real PC-FX capture of Queen of Queens. 0 is stock Mednafen."), MDFNST_FLOAT, "1920", "0", "10000" },
  { "pcfx.cd_spindown_s", MDFNSF_NOFLAGS, gettext_noop("CD drive idle time in seconds after which the next read pays a spin-up delay."), gettext_noop("10.5 is calibrated against load gaps in a real PC-FX capture of Queen of Queens."), MDFNST_FLOAT, "10.5", "0", "600" },
  { "pcfx.cd_spinup_ms_per_s", MDFNSF_NOFLAGS, gettext_noop("CD drive spin-up delay in milliseconds per second of idle beyond pcfx.cd_spindown_s."), gettext_noop("300 is calibrated against load gaps in a real PC-FX capture of Queen of Queens. 0 is stock Mednafen."), MDFNST_FLOAT, "300", "0", "10000" },
  { "pcfx.cd_spinup_max_ms", MDFNSF_NOFLAGS, gettext_noop("Upper limit in milliseconds of the CD drive spin-up delay."), gettext_noop("3900 is the delay at the longest idle in the calibration capture (23.5 s)."), MDFNST_FLOAT, "3900", "0", "10000" },
  { "pcfx.cd_sector_scale", MDFNSF_NOFLAGS, gettext_noop("Scale factor for the time the CD drive takes to deliver each sector."), gettext_noop("1.0 is the nominal 2x data rate and the calibrated value. Above 1.0 slows sustained reads."), MDFNST_FLOAT, "1.0", "0.5", "2.0" },
  { "pcfx.kbus_arbitration", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("KING K-BUS arbitration."), gettext_noop("Hudson C6272_2 3.2.2: KRAM requests are served BG, HuC6271, SCSI, CPU in that order. With pcfx.kram_cost_model 1: while a RAINBOW (HuC6271) transfer is enabled and every cycle of the KRAM bank it reads is taken by displayed BG fetches, SCSI DMA does not advance, as on a real PC-FX (diagnostic disc D2, tests 33 to 37, 60 fps capture at 720x480, 2026-11-27). With pcfx.kram_cost_model 0: SCSI DMA into, and CPU access to, a bank with no free cycle wait for blanking (the earlier model, not borne out by D2 tests 33 and 34)."), MDFNST_BOOL, "1" },
  { "pcfx.kbus_wait_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CPU clocks charged for a KRAM port access that waits for blanking (pcfx.kram_cost_model 0)."), gettext_noop("Used with pcfx.kbus_arbitration under pcfx.kram_cost_model 0. 34 is 1606 ns, Gameblabla's console figure for a KRAM write with every microprogram slot busy (PCFXemu DIAG12); diagnostic disc D2 measured 1259 to 1288 ns."), MDFNST_UINT, "34", "0", "4096" },
  { "pcfx.kram_cost_model", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CPU cost of KRAM data-port access."), gettext_noop("1: by the K-BUS cycles in use in the bank accessed, measured on a real PC-FX with diagnostic disc D2 (60 fps capture at 720x480, 2026-11-27): a write takes 379 ns with no cycle in use, 463 with 2, 583 to 588 with 4, 797 with 6, 1259 to 1288 with 8; planes hidden by priority use no cycles. Reads measured with diagnostic disc D4, test 17 (60 fps capture at 720x480, 2026-11-30): back-to-back IN.H 15.94 to 16.41 clocks with 0 to 3 cycles in use, 25.31 to 25.55 with 4 to 7, 82.50 with 8. 0: the fixed charges pcfx.kram_write_clocks and pcfx.king_io_clocks."), MDFNST_UINT, "1", "0", "1" },
  { "pcfx.king_io_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra CPU clocks per access to a KING port other than a KRAM data access."), gettext_noop("Measured on a real PC-FX with diagnostic disc D4, tests 07 and 18 (60 fps capture at 720x480, 2026-11-30): back-to-back IN.H from KING status and REG.30 7.24 clocks on the console, the same as every other video chip port, against 7.00 at 0 and 15.00 at 8; back-to-back OUT.H 5.71, against 3.94 at 0 and 11.94 at 8. 0 is stock timing and the closest value. The earlier default 8 was fitted to the speed of a CPU handshake read of the drive (diagnostic disc D1 test 03: 131072 bytes in 260 to 262 fields on the console, 204 to 213 here at 0); D4 shows the port charge does not account for that difference. Under pcfx.kram_cost_model 0 it is also charged on KRAM data reads."), MDFNST_UINT, "0", "0", "64" },
  { "pcfx.king_plane_table", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Show KING BG planes only in combinations the manual lists."), gettext_noop("Hudson C6272_3 Reference a) II lists 25 displayable combinations of planes by colour mode; a 16M or 64K plane is displayed alone. With this on, a combination outside the table shows no KING BG plane, as a real PC-FX did with diagnostic disc D1 (60 fps capture, 2026-11-27)."), MDFNST_BOOL, "1" },
  { "pcfx.kram_write_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra CPU clocks per write to KING's KRAM data port."), gettext_noop("Stock timing charges about 4 clocks per back-to-back OUT.H to KRAM; gameblabla measured about 12 on a real PC-FX (PCFXemu DIAG7). 0 is stock timing; 8 brings a write to the measured 12. No measurable effect on Queen of Queens FMV timing."), MDFNST_UINT, "8", "0", "64" },
  { "pcfx.ram_wait_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra CPU clocks per work RAM data access."), gettext_noop("Measured on a real PC-FX with diagnostic disc D3, test 03 (60 fps capture at 720x480, 2026-11-29): LD.W from work RAM 5.1 clocks on the console against 3.0 stock, ST.W 3.0 against 1.0. 0 is stock timing. Instruction fetches are not charged."), MDFNST_UINT, "2", "0", "16" },
  { "pcfx.ram_row_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CPU clocks for a work RAM data access on a new DRAM row."), gettext_noop("Measured on a real PC-FX with diagnostic disc D3, test 03 (60 fps capture at 720x480, 2026-11-29): two LD.Ws 512 KB apart 13.2 clocks a turn on the console; 2 with pcfx.ram_wait_clocks 2 gives 13.0. 3 is stock timing. Instruction fetches keep 3."), MDFNST_UINT, "2", "0", "16" },
  { "pcfx.rom_wait_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra CPU clocks per BIOS ROM data access."), gettext_noop("Measured on a real PC-FX with diagnostic disc D3, test 03 (60 fps capture at 720x480, 2026-11-29): LD.H from the BIOS ROM 6.1 clocks on the console against 5.0 stock. 0 is stock timing. Instruction fetches are not charged."), MDFNST_UINT, "1", "0", "16" },
  { "pcfx.vce_read_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra CPU clocks per HuC6261 port read."), gettext_noop("Measured on a real PC-FX with diagnostic disc D4, test 07 (60 fps capture at 720x480, 2026-11-30): back-to-back IN.H from the HuC6261 status 7.24 clocks on the console against 7.00 stock. Diagnostic disc D3 gave 8.2 for one read a loop turn, which D4 does not bear out. 0 is stock timing and the closest value."), MDFNST_UINT, "0", "0", "16" },
  { "pcfx.vdc_write_pace", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CPU clocks from a HuC6270 VRAM data write until the chip takes the next."), gettext_noop("Measured on a real PC-FX with diagnostic disc D3, test 03 (60 fps capture at 720x480, 2026-11-29): back-to-back OUT.H to HuC6270-A VRAM 16.2 clocks a write with the loop on the console (18.6 in burst mode) against 9.0 stock; 15 gives 17.0. A write that comes later than this costs nothing extra. 0 is stock timing (no pacing). Separate from pcfx.vdc_data_write_clocks, a fixed charge on every data-port write."), MDFNST_UINT, "15", "0", "256" },
  { "pcfx.vdc_read_pace", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CPU clocks from a HuC6270 VRAM read until the chip has the next word ready."), gettext_noop("Measured on a real PC-FX with diagnostic disc D4, test 11 (60 fps capture at 720x480, 2026-11-30): back-to-back IN.H from VRR 23.7 to 24.0 clocks on the console in display, blanking and burst mode, against 7.0 stock; the status register 7.0 on both. A read of VRR, or a write of MARR, starts the fetch of the next word; a read that comes later than the pace costs nothing extra. 0 is stock timing (no pacing)."), MDFNST_UINT, "20", "0", "256" },
  { "pcfx.interlace_odd_262", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Odd interlaced field 262 lines."), gettext_noop("Measured on a real PC-FX with diagnostic disc D4, test 14 (60 fps capture at 720x480, 2026-11-30): in interlace (HuC6261 picture mode 2) the even field runs rasters 0 to 262 and the odd field rasters 0 to 261, 525 lines a frame. Stock runs 263 lines in both. The odd field's display runs to its last raster, so its vertical blanking falls in the even field that follows. 0 is stock."), MDFNST_BOOL, "1" },
  { "pcfx.satb_dma_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("HuC6270 clocks a SATB DMA takes."), gettext_noop("Measured on a real PC-FX with diagnostic disc D4, test 12 (60 fps capture at 720x480, 2026-11-30): the SATB DMA end flag 4305 to 4320 CPU clocks after the start of vertical blanking on the console, against 4020 to 4050 stock, about 277 CPU clocks or 69 HuC6270 clocks later at the 5 MHz dot clock. 1093 gives 4305 to 4320. 1024 is stock. Measured at the 5 MHz dot clock only."), MDFNST_UINT, "1093", "256", "4096" },
  { "pcfx.psg_lfo_write_block", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("PSG channel 2 waveform writes ignored while the LFO is held."), gettext_noop("Hudson C6230 2.2.2: channel 2's waveform cannot be written while R09 is 80H or more. Diagnostic disc D4 test 26 on a real PC-FX (60 fps capture at 720x480, 2026-11-30) wrote channel 2's waveform while R09 held 80H. The console's channel 1 pitches were exactly those of a modulation datum of 0 (466, 583 and 27.3 Hz at depths 1, 2 and 3 for F 100H), so the writes did not happen. 0 is stock (writes taken)."), MDFNST_BOOL, "1" },
  { "pcfx.psg_volume_steps", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("PSG main volume and balance in even steps."), gettext_noop("Hudson C6230 R01 and R05: about 3 dB a step. Diagnostic disc D4 test 26 on a real PC-FX (60 fps capture at 720x480, 2026-11-30): main volume F to 1 and balance F to 1 in steps of 2.9 to 3.5 dB on the left channel. On the right channel the main volume steps below 8 were smaller (2.7 to 1.4 dB). Stock takes 4.5 dB from 9 to 8 and 1.5 dB from 8 to 7 (a table measured on the PC Engine's HuC6280). 1 makes the step from 9 to 8 3 dB and from 8 to 7 3 dB. 0 is stock."), MDFNST_BOOL, "1" },
  { "pcfx.muldiv_extra_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra CPU clocks per MUL and DIV."), gettext_noop("Measured on a real PC-FX with diagnostic disc D3, test 03 (60 fps capture at 720x480, 2026-11-29): MUL 14.0 clocks on the console against 13.0 stock, DIV 39.0 against 38.0. MULU and DIVU not measured and not changed. 0 is stock timing."), MDFNST_UINT, "1", "0", "16" },
  { "pcfx.field_flag_blanking", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("HuC6261 field flag reads even in vertical blanking."), gettext_noop("Measured on a real PC-FX with diagnostic disc D4, test 14 (60 fps capture at 720x480, 2026-11-30): in interlace the status register's field flag (bit 14) holds its field's value on every raster, blanking included, as stock. Diagnostic disc D3 read 0 in every field because it read the flag just after the vertical blanking interrupt, which for an odd field falls in the even field that follows (see pcfx.interlace_odd_262). 1 clears the flag outside lines 22 to 261, which the console does not do. 0 is stock and matches the console."), MDFNST_BOOL, "0" },
  { "pcfx.vdc_sm_sprite_limit", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("HuC6270 sprite limit from the line's timing."), gettext_noop("Measured on a real PC-FX with diagnostic disc D5 test 06 (60 fps capture at 720x480, 2026-11-30), 44 cases: the sprite patterns a line are those that fit in the time the display leaves free on the line, at most 16. Overhead 20 dots in SM 0 to SM 2 and 12 in SM 3; a pattern takes 4 dots in SM 0 and SM 1, 8 in SM 2 and 16 in SM 3. 256 dots at the 5 MHz dot clock: 16, 16, 8 and 4 in SM 0 to SM 3. 272 dots: 12, 12, 6 and 3. 344 dots at 7 MHz: 16, 16, 11 and 6. HDE, HSW and HDS make no difference. Displays wider than those take the 272 and 344 dot figures. 0 is stock (16 in every mode)."), MDFNST_BOOL, "1" },
  { "pcfx.fpu_operand_timing", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("V810 floating-point instruction times by operand."), gettext_noop("Measured on a real PC-FX with diagnostic disc D5 test 03 (60 fps capture at 720x480, 2026-11-30). ADDF.S and SUBF.S 22 clocks, 21 when the exponents differ by more than 24, 28 when the signs make it a subtraction and 11 when the result or an operand is 0. MULF.S 26, or 10 with an operand of 0. CVT.WS 8, or 5 for 0 and 16 for a value larger than 2^24. CVT.SW 14 and TRNC.SW 13, or 8 for 0 or a value of 2^23 or more. CMPF.S unchanged (7). 0 is stock (6 to 12 clocks whatever the operands)."), MDFNST_BOOL, "1" },
  { "pcfx.movbsu_timing", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("V810 MOVBSU time by length and bit offsets."), gettext_noop("Measured on a real PC-FX with diagnostic disc D5 test 04 (60 fps capture at 720x480, 2026-11-30): 32 clocks for a string within one word at source and destination, 41 for two words and 6.25 more for each word after that (78.8 for 256 bits), 2 more when either bit offset is not 0 (43.6 for 32 bits at offsets 3 and 5). 0 is stock (13 clocks for 8 bits, 97 for 256)."), MDFNST_BOOL, "1" },
  { "pcfx.irq_entry_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra V810 clocks on interrupt entry."), gettext_noop("Measured on a real PC-FX with diagnostic disc D5 test 05 (60 fps capture at 720x480, 2026-11-30): a timer interrupt with its handler adds 100.3 to 104.1 clocks to a run on the console and 54.4 stock. 48 brings it to 102.2. 0 is stock."), MDFNST_UINT, "48", "0", "1000" },
  { "pcfx.king_rst_irq", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("KING SCSI interrupt on a bus reset."), gettext_noop("Hudson C6272_1: a SCSI bus reset sets the SCSI block interrupt, KING status bit 14, which a read of REG.07 clears. On a real PC-FX the bit is set when a program starts after the BIOS's bus reset (diagnostic disc D4 test 16 and D5 test 12, 60 fps capture at 720x480, 2026-11-30: status 4050H, then 0007H after REG.07 is read). 0 is stock (a reset leaves the bit clear)."), MDFNST_BOOL, "1" },
  { "pcfx.cd_reset_unit_attention", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CD drive unit attention after a bus reset."), gettext_noop("A bus reset with RST held 25 microseconds or more (the SCSI-2 reset hold time) leaves a unit attention: until REQUEST SENSE, every command but INQUIRY ends in check condition with sense key 6, ASC 29H (SCSI-2 7.9). Diagnostic disc D5 test 12 on a real PC-FX (60 fps capture at 720x480, 2026-11-30): TEST UNIT READY after such a reset gave check condition and REQUEST SENSE gave sense key 6, ASC 29H, ASCQ 00H. The BIOS's own reset, RST set and cleared by two writes in a row, left none. Off by default: Tengai Makyo Karakuri Kakutouden (Far East of Eden) stops at a black screen after the BIOS loading screen with it on, and boots and plays with it off. 0 is stock (no unit attention)."), MDFNST_BOOL, "0" },
  { "pcfx.cd_ahead_sectors", MDFNSF_NOFLAGS, gettext_noop("CD drive read-ahead in sectors."), gettext_noop("After a read the drive goes on reading into its buffer at the disc's rate, up to this many sectors. A later read whose sectors are all in the buffer takes no seek and no spin-up delay. While the drive is still reading ahead, a read a little further on waits for its sectors when that is sooner than a seek. Diagnostic disc D5 on a real PC-FX (60 fps capture at 720x480, 2026-11-30): a read 10 sectors on after 5 to 30 s idle in 6 to 8 ms (test 15), reads 1 to 20 sectors on 0.1 s after a read in 1 to 5 ms and 50 sectors on in 117 to 130 ms, a seek (test 13), all 120 sectors of a read 2 s after a 1-sector read from the buffer (test 16), a sector read ahead still in the buffer after CD-DA had played (test 17). 120 is also the drive buffer size, pcfx.cd_buffer_kb 240. 0 is the previous behaviour (no read-ahead)."), MDFNST_UINT, "120", "0", "1024" },
  { "pcfx.psg_gain_db", MDFNSF_NOFLAGS, gettext_noop("PSG level against CD-DA and ADPCM, in dB."), gettext_noop("Diagnostic disc D5 test 18 on a real PC-FX (60 fps capture with sound, 2026-11-30): at full volumes the PSG sits 0.9 to 1.3 dB under CD-DA, against 3.3 dB under in stock Mednafen. 2.3 brings it to 1.0. 0 is stock."), MDFNST_FLOAT, "2.3", "-12", "12" },
  { "pcfx.vdc_data_write_clocks", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Extra CPU clocks per write to a VDC data port."), gettext_noop("Added to the stock 2 clocks for writes to the HuC6270 data ports (0x404, 0x504). 0 is stock timing and matches the Queen of Queens VS-screen name dissolve on a real PC-FX; 36 matches its pre-title black holds but slows the dissolve."), MDFNST_UINT, "0", "0", "256" },
  { "pcfx.cd_buffer_kb", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("CD drive read-ahead buffer size in kilobytes."), gettext_noop("240 is calibrated against a real PC-FX capture of Queen of Queens; 64 is stock Mednafen. Save states made with a different size do not restore the drive buffer."), MDFNST_UINT, "240", "16", "1024" },
  { "pcfx.cd_resume_level_kb", MDFNSF_NOFLAGS, gettext_noop("Buffered data level in kilobytes at which the CD drive restarts reading after its buffer filled."), gettext_noop("28 is calibrated against a real PC-FX capture of Queen of Queens. 0 restarts as soon as one sector fits (stock Mednafen)."), MDFNST_UINT, "28", "0", "1024" },
  { "pcfx.cd_resume_ms", MDFNSF_NOFLAGS, gettext_noop("Delay in milliseconds before the CD drive delivers data again after restarting."), gettext_noop("280 is calibrated against a real PC-FX capture of Queen of Queens. 0 is stock Mednafen."), MDFNST_FLOAT, "280", "0", "1000" },
  { "pcfx.chroma_gain", MDFNSF_NOFLAGS, gettext_noop("Chroma gain applied to the YUV to RGB matrix."), gettext_noop("Above 1.0 trims residual opposite-channel content out of saturated colours, turning bright red into crimson. 1.0 is plain BT.601; 1.1384 is the full limited-range to full-range chroma correction."), MDFNST_FLOAT, "0.96", "0.50", "2.00" },
  { "pcfx.gamma", MDFNSF_NOFLAGS, gettext_noop("Midtone gamma."), gettext_noop("Below 1.0 pulls midtones down while leaving black and white alone, which makes saturated colours read deeper and richer. 1.0 disables."), MDFNST_FLOAT, "0.97", "0.50", "2.00" },
  { "pcfx.ntsc", MDFNSF_NOFLAGS, gettext_noop("NTSC video signal simulation."), gettext_noop("Recreates the analog bandwidth limiting and chroma bleed a CRT performs, which fills in hard luma edges rather than merely blurring them. Widens output to 602 pixels, so xscale needs reducing to suit."), MDFNST_ENUM, "off", NULL, NULL, NULL, NULL, NTSCModeList },
  { "pcfx.ntsc.sharpness", MDFNSF_NOFLAGS, gettext_noop("NTSC edge sharpness."), gettext_noop("Lower values soften hard luma edges, which is what removes stair-stepping on diagonals."), MDFNST_FLOAT, "-0.20", "-2.0", "2.0" },
  { "pcfx.ntsc.resolution", MDFNSF_NOFLAGS, gettext_noop("NTSC image resolution."), gettext_noop("Lower values reduce horizontal detail, widening edge transitions."), MDFNST_FLOAT, "-0.25", "-2.0", "2.0" },
  { "pcfx.ntsc.brightness", MDFNSF_NOFLAGS, gettext_noop("NTSC brightness offset."), gettext_noop("The filter costs roughly 5%% brightness; the default compensates for it. Offset from the preset, 0.0 leaves it alone."), MDFNST_FLOAT, "0.05", "-1.0", "1.0" },
  { "pcfx.ntsc.contrast", MDFNSF_NOFLAGS, gettext_noop("NTSC contrast offset."), nullptr, MDFNST_FLOAT, "0.0", "-1.0", "1.0" },
  { "pcfx.ntsc.bleed", MDFNSF_NOFLAGS, gettext_noop("NTSC colour bleed."), nullptr, MDFNST_FLOAT, "0.0", "-2.0", "2.0" },
  { "pcfx.ntsc.fringing", MDFNSF_NOFLAGS, gettext_noop("NTSC colour fringing on brightness changes."), nullptr, MDFNST_FLOAT, "0.0", "-2.0", "2.0" },
  { "pcfx.ntsc.edge_lo", MDFNSF_NOFLAGS, gettext_noop("NTSC edge gate, lower threshold."), gettext_noop("Local contrast below this gets no edge reconstruction, so the console's own gradient steps are not sharpened into visible bands. Set both thresholds to 0 to filter everything, as before."), MDFNST_UINT, "14", "0", "255" },
  { "pcfx.ntsc.edge_hi", MDFNSF_NOFLAGS, gettext_noop("NTSC edge gate, upper threshold."), gettext_noop("Local contrast at or above this gets the filter in full. Between the two thresholds it fades in."), MDFNST_UINT, "44", "0", "255" },
  { "pcfx.cdspeed", MDFNSF_EMU_STATE | MDFNSF_UNTRUSTED_SAFE, gettext_noop("Emulated CD-ROM speed."), gettext_noop("Setting the value higher than 2, the default, will decrease loading times in most games by some degree."), MDFNST_UINT, "2", "2", "10" },

  { "pcfx.nospritelimit", MDFNSF_NOFLAGS, gettext_noop("Remove 16-sprites-per-scanline hardware limit."), NULL, MDFNST_BOOL, "0" },
  { "pcfx.high_dotclock_width", MDFNSF_NOFLAGS, gettext_noop("Emulated width for 7.16MHz dot-clock mode."), gettext_noop("Lower values are faster, but will cause some degree of pixel distortion."), MDFNST_ENUM, "1024", NULL, NULL, NULL, NULL, HDCWidthList },

  { "pcfx.slstart", MDFNSF_NOFLAGS, gettext_noop("First rendered scanline."), NULL, MDFNST_UINT, "4", "0", "239" },
  { "pcfx.slend", MDFNSF_NOFLAGS, gettext_noop("Last rendered scanline."), NULL, MDFNST_UINT, "235", "0", "239" },

  { "pcfx.rainbow.chromaip", MDFNSF_NOFLAGS, gettext_noop("Enable bilinear interpolation on the chroma channel of RAINBOW YUV output."), gettext_noop("This is an enhancement-related setting.  Enabling it may cause graphical glitches with some games."), MDFNST_BOOL, "0" },

  { "pcfx.adpcm.suppress_channel_reset_clicks", MDFNSF_NOFLAGS, gettext_noop("Hack to suppress clicks caused by forced channel resets."), NULL, MDFNST_BOOL, "1" },

  // Hack that emulates the codec a buggy ADPCM encoder used for some games' ADPCM.  Not enabled by default because it makes some games(with 
  //correctly-encoded  ADPCM?) sound worse
  { "pcfx.adpcm.emulate_buggy_codec", MDFNSF_NOFLAGS, gettext_noop("Hack that emulates the codec a buggy ADPCM encoder used for some games' ADPCM."), NULL, MDFNST_BOOL, "0" },

  { "pcfx.resamp_quality", MDFNSF_NOFLAGS, gettext_noop("Sound quality."), gettext_noop("Higher values correspond to better SNR and better preservation of higher frequencies(\"brightness\"), at the cost of increased computational complexity and a negligible increase in latency."), MDFNST_INT, "3", "0", "5" },
  { "pcfx.resamp_rate_error", MDFNSF_NOFLAGS, gettext_noop("Output rate tolerance."), gettext_noop("Lower values correspond to better matching of the output rate of the resampler to the actual desired output rate, at the expense of increased RAM usage and poorer CPU cache utilization."), MDFNST_FLOAT, "0.0000009", "0.0000001", "0.0000350" },

  { NULL }
};


static const FileExtensionSpecStruct KnownExtensions[] =
{
 //{ ".ex", gettext_noop("PC-FX HuEXE") },
 { NULL, 0, NULL }
};

}

using namespace MDFN_IEN_PCFX;

MDFN_HIDE extern const MDFNGI EmulatedPCFX =
{
 "pcfx",
 "PC-FX",
 KnownExtensions,
 MODPRIO_INTERNAL_HIGH,
 #ifdef WANT_DEBUGGER
 &PCFXDBGInfo,
 #else
 NULL,
 #endif
 PCFXPortInfo,
 NULL,
 NULL,
 NULL,
 LoadCD,
 TestMagicCD,
 CloseGame,

 KING_SetLayerEnableMask,
 "BG0\0BG1\0BG2\0BG3\0VDC-A BG\0VDC-A SPR\0VDC-B BG\0VDC-B SPR\0RAINBOW\0",

 NULL,
 NULL,

 NULL,
 0,

 CheatInfo_Empty,

 false,
 StateAction,
 Emulate,
 FXINPUT_TransformInput,
 FXINPUT_SetInput,
 SetMedia,
 DoSimpleCommand,
 NULL,
 PCFXSettings,
 MDFN_MASTERCLOCK_FIXED(PCFX_MASTER_CLOCK),
 0,

 EVFSUPPORT_NONE,

 true,  // Multires possible?

 0,   // lcm_width
 0,   // lcm_height
 NULL,  // Dummy

 288,	// Nominal width
 240,	// Nominal height

 1024,	// Framebuffer width
 512,	// Framebuffer height

 2,     // Number of output sound channels
};

