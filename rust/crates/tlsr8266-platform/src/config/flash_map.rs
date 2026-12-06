//! The declared flash layout and the factory-reset erase plan.

/// Size of one erasable flash sector, and the granularity of every region in
/// [`FLASH_MAP`].
pub const SECTOR_SIZE: u32 = 0x1000;

/// First byte past the 512 KiB flash the map describes.
pub const FLASH_END: u32 = 0x80000;

/// What an ordinary factory reset does with one region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetPolicy {
    /// Never erased by an ordinary factory reset; the owner decides when it goes.
    Preserve,
    /// Erased by an ordinary factory reset, in ascending address order.
    Erase,
    /// Not erased by an ordinary factory reset; the owning subsystem's contract
    /// governs the sector. OTA owns its two regions, and the reset-count sector
    /// is additionally erased last, exactly once, by [`ResetErasePlan`].
    Special,
}

/// What a region holds.
///
/// Every kind is declared once except [`RegionKind::Reserved`], which the map
/// repeats so each reserved span carries its own reset policy.
///
/// # Contract
///
/// - **Owner**: platform.
/// - **Context**: compile time or any context; a plain value.
/// - **Blocking**: n/a — a value.
/// - **Allocation**: n/a — a value.
/// - **Errors**: n/a — every kind is declared in `FLASH_MAP`.
/// - **Mutates**: n/a — `Product` is the only region a product owns, through
///   `flash::product_store`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegionKind {
    Firmware,
    OtaReady,
    OtaStaging,
    Reserved,
    Mac,
    Pairing,
    Product,
    DeviceGroup,
    ResetCount,
    Panic,
}

/// One half-open `[start, end)` flash region and its reset policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Region {
    pub kind: RegionKind,
    pub start: u32,
    pub end: u32,
    pub policy: ResetPolicy,
}

/// The declared layout of the 512 KiB flash.
///
/// This is the single source of every flash address and of every sector's reset
/// fate: the OTA staging layout, the panic record and the product's own storage
/// sector all read their addresses from here, and one erase plan drives factory
/// reset. Ordinary const data, promoted to `'static`, so a caller can hold the
/// region slice without an allocator.
#[derive(Clone, Copy, Debug)]
pub struct FlashMap {
    regions: &'static [Region],
}

/// The map, as one const table.
const REGIONS: &[Region] = &[
    Region {
        kind: RegionKind::Firmware,
        start: 0x00000,
        end: 0x3F000,
        policy: ResetPolicy::Preserve,
    },
    Region {
        kind: RegionKind::OtaReady,
        start: 0x3F000,
        end: 0x40000,
        policy: ResetPolicy::Special,
    },
    Region {
        kind: RegionKind::OtaStaging,
        start: 0x40000,
        end: 0x60000,
        policy: ResetPolicy::Special,
    },
    Region {
        kind: RegionKind::Reserved,
        start: 0x60000,
        end: 0x76000,
        policy: ResetPolicy::Preserve,
    },
    Region {
        kind: RegionKind::Mac,
        start: 0x76000,
        end: 0x77000,
        policy: ResetPolicy::Preserve,
    },
    Region {
        kind: RegionKind::Pairing,
        start: 0x77000,
        end: 0x78000,
        policy: ResetPolicy::Erase,
    },
    Region {
        kind: RegionKind::Product,
        start: 0x78000,
        end: 0x79000,
        policy: ResetPolicy::Erase,
    },
    Region {
        kind: RegionKind::DeviceGroup,
        start: 0x79000,
        end: 0x7A000,
        policy: ResetPolicy::Erase,
    },
    Region {
        kind: RegionKind::ResetCount,
        start: 0x7A000,
        end: 0x7B000,
        policy: ResetPolicy::Special,
    },
    Region {
        kind: RegionKind::Panic,
        start: 0x7B000,
        end: 0x7C000,
        policy: ResetPolicy::Erase,
    },
    Region {
        kind: RegionKind::Reserved,
        start: 0x7C000,
        end: 0x7D000,
        policy: ResetPolicy::Erase,
    },
    Region {
        kind: RegionKind::Reserved,
        start: 0x7D000,
        end: 0x7E000,
        policy: ResetPolicy::Erase,
    },
    Region {
        kind: RegionKind::Reserved,
        start: 0x7E000,
        end: 0x7F000,
        policy: ResetPolicy::Erase,
    },
    Region {
        kind: RegionKind::Reserved,
        start: 0x7F000,
        end: 0x80000,
        policy: ResetPolicy::Erase,
    },
];

/// The one flash map.
///
/// # Contract
///
/// - **Owner**: platform; products only read it.
/// - **Context**: compile time; any context may read it.
/// - **Blocking**: n/a — const data.
/// - **Allocation**: none; a `'static` const table.
/// - **Errors**: n/a — fixed; one product sector at `0x78000`, 4 KiB, erased on factory reset.
/// - **Mutates**: n/a — more product flash is a platform map change.
pub const FLASH_MAP: FlashMap = FlashMap::new();

impl FlashMap {
    const fn new() -> Self {
        Self { regions: REGIONS }
    }

    /// Every region, in ascending address order.
    pub const fn regions(&self) -> &'static [Region] {
        self.regions
    }

    /// The first region of `kind`.
    ///
    /// [`RegionKind::Reserved`] repeats, so it answers with the first reserved
    /// span; every other kind is unique and the const proof below pins that.
    pub const fn region(&self, kind: RegionKind) -> Region {
        let mut i = 0;
        while i < self.regions.len() {
            let region = self.regions[i];
            if region.kind as u8 == kind as u8 {
                return region;
            }
            i += 1;
        }
        panic!("the flash map declares no region of this kind")
    }

    /// The erase order an ordinary factory reset uses.
    pub const fn reset_erase_plan(&self) -> ResetErasePlan {
        ResetErasePlan {
            map: *self,
            region: 0,
            offset: 0,
            emitted_reset_count: false,
        }
    }
}

/// The sectors an ordinary factory reset erases: every [`ResetPolicy::Erase`]
/// sector in ascending address order, then the reset-count sector exactly once,
/// last.
///
/// The reset-count sector carries [`ResetPolicy::Special`] because the sequence
/// state that makes the reset resumable lives in it: erasing it last means a
/// power loss partway through still leaves the pointer to the partly erased
/// configuration. Nothing in the plan depends on which slot is active, so slot
/// index `0` and any nonzero index produce the same order.
#[derive(Clone, Copy, Debug)]
pub struct ResetErasePlan {
    map: FlashMap,
    region: usize,
    /// Byte offset inside the current region.
    offset: u32,
    emitted_reset_count: bool,
}

impl Iterator for ResetErasePlan {
    type Item = u32;

    fn next(&mut self) -> Option<u32> {
        while self.region < self.map.regions.len() {
            let region = self.map.regions[self.region];
            if matches!(region.policy, ResetPolicy::Erase)
                && region.start + self.offset < region.end
            {
                let addr = region.start + self.offset;
                self.offset += SECTOR_SIZE;
                return Some(addr);
            }
            self.region += 1;
            self.offset = 0;
        }

        if !self.emitted_reset_count {
            self.emitted_reset_count = true;
            return Some(self.map.region(RegionKind::ResetCount).start);
        }

        None
    }
}

/// Occurrence count each kind must have.
///
/// Deliberately an exhaustive `match` with no default arm: adding a
/// [`RegionKind`] variant fails to compile here instead of silently escaping the
/// proof below.
const fn expected_occurrences(kind: RegionKind) -> u32 {
    match kind {
        RegionKind::Reserved => 5,
        RegionKind::Firmware
        | RegionKind::OtaReady
        | RegionKind::OtaStaging
        | RegionKind::Mac
        | RegionKind::Pairing
        | RegionKind::Product
        | RegionKind::DeviceGroup
        | RegionKind::ResetCount
        | RegionKind::Panic => 1,
    }
}

/// Every kind the map can declare, so the occurrence proof covers all of them.
const REGION_KINDS: [RegionKind; 10] = [
    RegionKind::Firmware,
    RegionKind::OtaReady,
    RegionKind::OtaStaging,
    RegionKind::Reserved,
    RegionKind::Mac,
    RegionKind::Pairing,
    RegionKind::Product,
    RegionKind::DeviceGroup,
    RegionKind::ResetCount,
    RegionKind::Panic,
];

// The map's compile-time proof: sorted, contiguous, 4 KiB aligned, no overlap,
// exact `0x00000..0x80000` coverage, one region of every kind except the
// repeated reserved spans, a 32-sector staging area, and the policies the reset
// contract depends on.
//
// The proof is an ordinary `const fn` over a region table rather than an inline
// block, so the host tests can feed it deliberately broken tables and assert it
// rejects them — the same shape as [`super::peripheral::claims_are_valid`].
const _: () = assert!(flash_map_is_valid(REGIONS));

/// How many regions of `kind` `regions` declares.
const fn count_of(regions: &[Region], kind: RegionKind) -> u32 {
    let mut count = 0;
    let mut i = 0;
    while i < regions.len() {
        if regions[i].kind as u8 == kind as u8 {
            count += 1;
        }
        i += 1;
    }
    count
}

/// The first region of `kind`, or `None` when the table declares none.
const fn first_region_of(regions: &[Region], kind: RegionKind) -> Option<Region> {
    let mut i = 0;
    while i < regions.len() {
        if regions[i].kind as u8 == kind as u8 {
            return Some(regions[i]);
        }
        i += 1;
    }
    None
}

/// Whether the first region of `kind` carries exactly `policy`.
const fn has_policy(regions: &[Region], kind: RegionKind, policy: ResetPolicy) -> bool {
    match first_region_of(regions, kind) {
        Some(region) => region.policy as u8 == policy as u8,
        None => false,
    }
}

/// Whether `regions` is a valid flash map.
///
/// A valid table is sorted, contiguous, 4 KiB aligned, starts at `0` and ends at
/// [`FLASH_END`] (so coverage is exact and no region overlaps another), declares
/// every [`REGION_KINDS`] entry the number of times
/// [`expected_occurrences`] requires, has a 32-sector staging area, and carries
/// the reset policy each kind's contract depends on.
///
/// `false` is the whole answer: the caller is a compile-time `assert!`, where
/// there is no runtime to report to. The host tests name which invariant they
/// broke in the test that feeds the broken table.
const fn flash_map_is_valid(regions: &[Region]) -> bool {
    // A table with no regions has no first or last region to anchor coverage.
    if regions.is_empty() {
        return false;
    }

    let mut i = 0;
    while i < regions.len() {
        let region = regions[i];
        if region.start >= region.end {
            return false;
        }
        if !region.start.is_multiple_of(SECTOR_SIZE) || !region.end.is_multiple_of(SECTOR_SIZE) {
            return false;
        }
        if i == 0 {
            if region.start != 0 {
                return false;
            }
        } else if regions[i - 1].end != region.start {
            // Sorted, contiguous and non-overlapping all at once: the previous
            // region must end exactly where this one begins, so a gap and an
            // overlap are both rejected.
            return false;
        }
        i += 1;
    }
    if regions[regions.len() - 1].end != FLASH_END {
        return false;
    }

    let mut k = 0;
    while k < REGION_KINDS.len() {
        if count_of(regions, REGION_KINDS[k]) != expected_occurrences(REGION_KINDS[k]) {
            return false;
        }
        k += 1;
    }

    // The staging area is exactly the 32 sectors the OTA copier erases.
    let staging = match first_region_of(regions, RegionKind::OtaStaging) {
        Some(region) => region,
        None => return false,
    };
    if staging.end - staging.start != 32 * SECTOR_SIZE {
        return false;
    }

    // Ordinary factory reset may never touch these, and must erase those.
    has_policy(regions, RegionKind::Firmware, ResetPolicy::Preserve)
        && has_policy(regions, RegionKind::Mac, ResetPolicy::Preserve)
        && has_policy(regions, RegionKind::OtaReady, ResetPolicy::Special)
        && has_policy(regions, RegionKind::OtaStaging, ResetPolicy::Special)
        && has_policy(regions, RegionKind::ResetCount, ResetPolicy::Special)
        && has_policy(regions, RegionKind::Pairing, ResetPolicy::Erase)
        && has_policy(regions, RegionKind::Product, ResetPolicy::Erase)
        && has_policy(regions, RegionKind::DeviceGroup, ResetPolicy::Erase)
        && has_policy(regions, RegionKind::Panic, ResetPolicy::Erase)
}

#[cfg(test)]
#[coverage(off)]
mod tests {
    use super::*;

    /// Sorted, contiguous, aligned and complete: the map is the whole flash.
    #[test]
    fn map_is_sorted_contiguous_aligned_and_complete() {
        let regions = FLASH_MAP.regions();
        let mut cursor = 0u32;
        for region in regions {
            assert!(region.start < region.end, "{region:?} is empty or inverted");
            assert_eq!(region.start % SECTOR_SIZE, 0, "{region:?} start alignment");
            assert_eq!(region.end % SECTOR_SIZE, 0, "{region:?} end alignment");
            assert_eq!(region.start, cursor, "{region:?} overlaps or leaves a gap");
            cursor = region.end;
        }
        assert_eq!(cursor, FLASH_END, "the map must cover the whole flash");
    }

    /// The real table with one entry replaced.
    ///
    /// Each negative test below changes exactly one field of one region, so the
    /// rejection is attributable to the invariant named in its doc comment
    /// rather than to a table that is broken in several ways at once.
    fn map_with(index: usize, region: Region) -> Vec<Region> {
        let mut regions = FLASH_MAP.regions().to_vec();
        regions[index] = region;
        regions
    }

    /// The extracted proof accepts the table the firmware ships with.
    #[test]
    fn flash_map_is_valid_accepts_the_real_map() {
        assert!(flash_map_is_valid(FLASH_MAP.regions()));
    }

    /// A region that does not start on a 4 KiB boundary is rejected: a sector is
    /// the erase unit, so a misaligned region start cannot be erased alone.
    #[test]
    fn flash_map_is_valid_rejects_a_misaligned_region() {
        let mac = FLASH_MAP.region(RegionKind::Mac);
        let regions = map_with(
            4,
            Region {
                start: mac.start + 8,
                end: mac.end + 8,
                ..mac
            },
        );
        assert!(!flash_map_is_valid(&regions));
    }

    /// Two regions that overlap are rejected: the second region would erase
    /// sectors the first owns, and both are aligned and non-empty.
    #[test]
    fn flash_map_is_valid_rejects_overlapping_regions() {
        let mac = FLASH_MAP.region(RegionKind::Mac);
        // Start the MAC region one sector early, so it overlaps the reserved gap.
        let regions = map_with(
            4,
            Region {
                start: mac.start - SECTOR_SIZE,
                ..mac
            },
        );
        assert!(!flash_map_is_valid(&regions));
    }

    /// A hole in coverage is rejected: every byte of the 512 KiB flash must
    /// belong to exactly one region, or a reset could leave unknown bytes live.
    #[test]
    fn flash_map_is_valid_rejects_a_gap_in_coverage() {
        let reserved = FLASH_MAP.regions()[3];
        let regions = map_with(
            3,
            Region {
                end: reserved.end - SECTOR_SIZE,
                ..reserved
            },
        );
        assert!(!flash_map_is_valid(&regions));
    }

    /// A second region of a kind the map declares once is rejected.
    ///
    /// Renaming the reserved gap to `Firmware` keeps the table sorted, aligned,
    /// contiguous and complete, so only the occurrence proof can reject it.
    #[test]
    fn flash_map_is_valid_rejects_a_duplicated_singleton_region() {
        let reserved = FLASH_MAP.regions()[3];
        let regions = map_with(
            3,
            Region {
                kind: RegionKind::Firmware,
                ..reserved
            },
        );
        assert!(!flash_map_is_valid(&regions));
    }

    #[test]
    fn every_kind_is_declared_the_expected_number_of_times() {
        for kind in REGION_KINDS {
            assert_eq!(
                count_of(FLASH_MAP.regions(), kind),
                expected_occurrences(kind),
                "{kind:?} occurrence count"
            );
        }
    }

    /// The plan reproduces the pinned erase order exactly.
    #[test]
    fn reset_erase_plan_matches_the_pinned_order() {
        let plan: Vec<u32> = FLASH_MAP.reset_erase_plan().collect();
        assert_eq!(
            plan,
            vec![0x77000, 0x78000, 0x79000, 0x7B000, 0x7C000, 0x7D000, 0x7E000, 0x7F000, 0x7A000,]
        );
    }

    /// MAC, the OTA ready sentinel and the staging area never appear in the
    /// plan; the four free sectors do.
    #[test]
    fn reset_erase_plan_protects_mac_and_ota_and_covers_the_free_sectors() {
        let plan: Vec<u32> = FLASH_MAP.reset_erase_plan().collect();

        assert!(!plan.contains(&FLASH_MAP.region(RegionKind::Mac).start));
        assert!(!plan.contains(&FLASH_MAP.region(RegionKind::OtaReady).start));
        for sector in 0..32 {
            assert!(!plan.contains(&(0x40000 + sector * SECTOR_SIZE)));
        }

        for start in [0x7C000, 0x7D000, 0x7E000, 0x7F000] {
            assert_eq!(
                plan.iter().filter(|&&addr| addr == start).count(),
                1,
                "free sector {start:#x} must be erased once"
            );
        }
    }

    /// The reset-count sector appears exactly once and last, and nothing follows
    /// it however often the plan is polled.
    #[test]
    fn reset_erase_plan_erases_the_reset_count_sector_once_and_last() {
        let mut plan = FLASH_MAP.reset_erase_plan();
        let seen: Vec<u32> = plan.by_ref().collect();
        assert_eq!(seen.last(), Some(&0x7A000));
        assert_eq!(seen.iter().filter(|&&addr| addr == 0x7A000).count(), 1);
        assert_eq!(plan.next(), None, "an exhausted plan stays exhausted");
    }
}
