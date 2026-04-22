/** @file
 *
 *  Copyright (c) 2024, StarFive Technology Co., Ltd. All rights reserved.<BR>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
**/

#ifndef PF_RAM_DISK_H__
#define PF_RAM_DISK_H__

#define PR_RAMDISK_SIZE 120000000 //MB (need to be larger than filesystem)

/* FAT16 Header Boot Sector Definition */
typedef struct
{
  /* Boot Sector Basic */
  UINT8 Ia32Jump[3];
  UINT8 OemId[8];
  UINT8 SectorSize[2];
  UINT8 SectorsPerCluster;
  UINT8 ReservedSectors[2];
  UINT8 NumFats;
  UINT8 RootEntries[2];
  UINT8 Sectors[2];
  UINT8 Media;
  UINT8 SectorsPerFat[2];
  UINT8 SectorsPerTrack[2];
  UINT8 Heads[2];
  UINT8 HiddenSectors[4];
  UINT8 LargeSectors[4];

  /* Boot Sector Extended */
  UINT8 LargeSectorsPerFat[4];
  UINT8 ExtendedFlags[2];
  UINT8 FsVersion[2];
  UINT8 RootDirFirstCluster[4];
  UINT8 FsInfoSector[2];
  UINT8 BackupBootSector[2];
  UINT8 Reserved[12];
  UINT8 PhysicalDriveNumber;
  UINT8 CurrentHead;
  UINT8 Signature;
  UINT8 Id[4];
  UINT8 FatLabel[11];
  UINT8 SystemId[8];
} PF_FAT16_HDR;

#endif /* PF_RAM_DISK_H__ */
