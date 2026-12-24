//! Minimal FAT12 formatter invoked ONLY on provably brand-new blank factory media.
//!
//! Existing or user-reformatted partitions are NEVER inspected or overwritten here.

use crate::storage::{BlockDevice, StorageError, BLOCK_SIZE};

const PARTITION_START_LBA: u32 = 1;
const PARTITION_TYPE_FAT12: u8 = 0x01;
const RESERVED_SECTORS: u16 = 1;
const FAT_COUNT: u8 = 2;
const ROOT_DIR_ENTRIES: u16 = 32;
const MEDIA_DESCRIPTOR: u8 = 0xF8;
const FAT12_MAX_CLUSTERS: u32 = 0x0FF4;

const OEM_NAME: &[u8; 8] = b"FRAMDISK";
const FS_TYPE: &[u8; 8] = b"FAT12   ";
pub const DEFAULT_VOLUME_LABEL: [u8; 11] = *b"FERAMDISK  ";

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
struct Fat12Geometry {
    sectors_per_cluster: u8,
    fat_sectors: u16,
    root_dir_sectors: u16,
}

/// Formats `storage` with an MBR + single FAT12 partition starting at LBA 1.
pub async fn format_fat12<B: BlockDevice>(
    storage: &mut B,
    volume_label: [u8; 11],
) -> Result<(), StorageError> {
    if storage.is_write_protected() {
        return Err(StorageError::WriteProtected);
    }

    let total_blocks = storage.block_count();
    if total_blocks <= PARTITION_START_LBA + 4 {
        return Err(StorageError::OutOfRange);
    }

    let partition_blocks = total_blocks - PARTITION_START_LBA;
    let geom = calculate_geometry(partition_blocks);

    let mbr = build_mbr(partition_blocks);
    storage.write_blocks(0, &mbr).await?;

    let vbr = build_boot_sector(partition_blocks, geom, volume_label);
    storage.write_blocks(PARTITION_START_LBA, &vbr).await?;

    for i in 0..geom.fat_sectors as u32 {
        let mut sector = [0u8; BLOCK_SIZE];
        if i == 0 {
            sector[0] = MEDIA_DESCRIPTOR;
            sector[1] = 0xFF;
            sector[2] = 0xFF;
        }
        let fat1_lba = PARTITION_START_LBA + RESERVED_SECTORS as u32 + i;
        let fat2_lba = fat1_lba + geom.fat_sectors as u32;
        storage.write_blocks(fat1_lba, &sector).await?;
        storage.write_blocks(fat2_lba, &sector).await?;
    }

    let root_start = PARTITION_START_LBA
        + RESERVED_SECTORS as u32
        + (geom.fat_sectors as u32) * (FAT_COUNT as u32);
    for i in 0..geom.root_dir_sectors as u32 {
        let mut sector = [0u8; BLOCK_SIZE];
        if i == 0 {
            // Write Volume Label directory entry (attr = 0x08) so OS shows volume label cleanly.
            sector[0..11].copy_from_slice(&volume_label);
            sector[11] = 0x08;
        }
        storage.write_blocks(root_start + i, &sector).await?;
    }

    storage.flush().await
}

fn build_mbr(partition_blocks: u32) -> [u8; BLOCK_SIZE] {
    let mut sector = [0u8; BLOCK_SIZE];
    sector[446] = 0x00;
    sector[447] = 0x01;
    sector[448] = 0x01;
    sector[449] = 0x00;
    sector[450] = PARTITION_TYPE_FAT12;
    sector[451] = 0xFE;
    sector[452] = 0xFF;
    sector[453] = 0xFF;
    sector[454..458].copy_from_slice(&PARTITION_START_LBA.to_le_bytes());
    sector[458..462].copy_from_slice(&partition_blocks.to_le_bytes());
    sector[510] = 0x55;
    sector[511] = 0xAA;
    sector
}

fn build_boot_sector(
    partition_blocks: u32,
    geom: Fat12Geometry,
    volume_label: [u8; 11],
) -> [u8; BLOCK_SIZE] {
    let mut sector = [0u8; BLOCK_SIZE];
    sector[0..3].copy_from_slice(&[0xEB, 0x3C, 0x90]);
    sector[3..11].copy_from_slice(OEM_NAME);
    sector[11..13].copy_from_slice(&(BLOCK_SIZE as u16).to_le_bytes());
    sector[13] = geom.sectors_per_cluster;
    sector[14..16].copy_from_slice(&RESERVED_SECTORS.to_le_bytes());
    sector[16] = FAT_COUNT;
    sector[17..19].copy_from_slice(&ROOT_DIR_ENTRIES.to_le_bytes());
    if partition_blocks <= u16::MAX as u32 {
        sector[19..21].copy_from_slice(&(partition_blocks as u16).to_le_bytes());
    } else {
        sector[32..36].copy_from_slice(&partition_blocks.to_le_bytes());
    }
    sector[21] = MEDIA_DESCRIPTOR;
    sector[22..24].copy_from_slice(&geom.fat_sectors.to_le_bytes());
    sector[24..26].copy_from_slice(&32u16.to_le_bytes());
    sector[26..28].copy_from_slice(&64u16.to_le_bytes());
    sector[28..32].copy_from_slice(&PARTITION_START_LBA.to_le_bytes());
    sector[36] = 0x80;
    sector[38] = 0x29;
    sector[39..43].copy_from_slice(&0x4652_4D32u32.to_le_bytes());
    sector[43..54].copy_from_slice(&volume_label);
    sector[54..62].copy_from_slice(FS_TYPE);
    sector[510] = 0x55;
    sector[511] = 0xAA;
    sector
}

fn calculate_geometry(partition_blocks: u32) -> Fat12Geometry {
    let root_dir_sectors = ((ROOT_DIR_ENTRIES as u32) * 32).div_ceil(BLOCK_SIZE as u32) as u16;
    for spc in [1u8, 2, 4, 8, 16, 32, 64] {
        let fat_sectors = calculate_fat_sectors(partition_blocks, spc, root_dir_sectors);
        let non_data = RESERVED_SECTORS as u32
            + (FAT_COUNT as u32) * (fat_sectors as u32)
            + root_dir_sectors as u32;
        let clusters = partition_blocks.saturating_sub(non_data) / spc as u32;
        if clusters <= FAT12_MAX_CLUSTERS {
            return Fat12Geometry {
                sectors_per_cluster: spc,
                fat_sectors,
                root_dir_sectors,
            };
        }
    }
    let fat_sectors = calculate_fat_sectors(partition_blocks, 64, root_dir_sectors);
    Fat12Geometry {
        sectors_per_cluster: 64,
        fat_sectors,
        root_dir_sectors,
    }
}

fn calculate_fat_sectors(partition_blocks: u32, spc: u8, root_dir_sectors: u16) -> u16 {
    let mut fat_sectors = 1u32;
    loop {
        let non_data = RESERVED_SECTORS as u32
            + root_dir_sectors as u32
            + (FAT_COUNT as u32) * fat_sectors;
        let clusters = partition_blocks.saturating_sub(non_data) / spc as u32;
        let required_bytes = ((clusters + 2) * 3).div_ceil(2);
        let required_sectors = required_bytes.div_ceil(BLOCK_SIZE as u32).max(1);
        if required_sectors <= fat_sectors {
            return fat_sectors as u16;
        }
        fat_sectors = required_sectors;
    }
}
