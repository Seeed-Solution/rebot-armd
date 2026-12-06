use core::fmt;
use core::ops::Deref;

use serde::{Deserialize, Deserializer, Serialize, Serializer};

use super::{FaultCode, FaultKind, SafetyManager};

const MAX_FAULT_CODES: usize = FaultCode::ALL.len();

/// Fixed-capacity, allocation-free list of latched [`FaultCode`]s (`observation.faults`),
/// ordered with the primary fault (`observation.fault.code`) first and remaining latched codes
/// by descending severity rank.
#[derive(Clone, Copy)]
pub struct FaultCodeList {
    codes: [FaultCode; MAX_FAULT_CODES],
    len: u8,
}

impl FaultCodeList {
    pub const fn empty() -> Self {
        Self {
            codes: [FaultCode::Other; MAX_FAULT_CODES],
            len: 0,
        }
    }

    #[inline]
    pub fn as_slice(&self) -> &[FaultCode] {
        &self.codes[..usize::from(self.len).min(MAX_FAULT_CODES)]
    }

    #[inline]
    pub fn len(&self) -> usize {
        usize::from(self.len).min(MAX_FAULT_CODES)
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn iter(&self) -> core::slice::Iter<'_, FaultCode> {
        self.as_slice().iter()
    }

    pub fn push_unique(&mut self, code: FaultCode) {
        if self.as_slice().contains(&code) {
            return;
        }
        let idx = usize::from(self.len);
        if idx < MAX_FAULT_CODES {
            self.codes[idx] = code;
            self.len += 1;
        }
    }
}

impl Default for FaultCodeList {
    fn default() -> Self {
        Self::empty()
    }
}

impl Deref for FaultCodeList {
    type Target = [FaultCode];

    #[inline]
    fn deref(&self) -> &Self::Target {
        self.as_slice()
    }
}

impl PartialEq for FaultCodeList {
    #[inline]
    fn eq(&self, other: &Self) -> bool {
        self.as_slice() == other.as_slice()
    }
}

impl Eq for FaultCodeList {}

impl fmt::Debug for FaultCodeList {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_list().entries(self.as_slice()).finish()
    }
}

impl Serialize for FaultCodeList {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.as_slice().serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for FaultCodeList {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Visitor;
        impl<'de> serde::de::Visitor<'de> for Visitor {
            type Value = FaultCodeList;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(f, "a sequence of at most {MAX_FAULT_CODES} FaultCode values")
            }

            fn visit_seq<A: serde::de::SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
                let mut out = FaultCodeList::empty();
                let mut count = 0usize;
                while let Some(code) = seq.next_element::<FaultCode>()? {
                    if count >= MAX_FAULT_CODES {
                        return Err(serde::de::Error::custom("faults list exceeds FaultCode::ALL.len()"));
                    }
                    out.codes[count] = code;
                    count += 1;
                }
                out.len = count as u8;
                Ok(out)
            }
        }
        deserializer.deserialize_seq(Visitor)
    }
}

impl SafetyManager {
    /// All currently latched fault codes, primary (`self.fault_code()`) first, with remaining
    /// codes ordered by descending severity rank (0 heap allocations).
    pub fn latched_faults(&self) -> FaultCodeList {
        let mut out = FaultCodeList::empty();
        let primary = self.fault_code();
        if let Some(code) = primary {
            out.push_unique(code);
        }
        let mut code_mask = self.latched_fault_codes;
        for kind in FaultKind::ALL {
            if self.has_latched_fault_kind(kind) {
                code_mask |= self.detail_code_for(kind).bit();
            }
        }
        if code_mask == 0 {
            return out;
        }
        for rank in (0..=9u8).rev() {
            for &code in FaultCode::ALL {
                if (code_mask & code.bit()) != 0 && FaultKind::from_code(code).severity(code) == rank {
                    out.push_unique(code);
                }
            }
        }
        out
    }
}
