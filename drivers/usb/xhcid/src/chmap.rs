//! Per-entry locked map, replacing the `chashmap` crate in xhcid (old-tracker#30).
//!
//! chashmap is open addressing with tombstones: `remove` leaves a `Removed` bucket, only a resize
//! clears them, and a resize happens only when the live count grows. xhcid's `handles` map sees one
//! insert + one remove per scheme open/close (every control transfer opens `request`), so with a
//! small live count the table slowly fills with tombstones and every miss (each `insert` of a fresh
//! handle number) scans a longer and longer cluster. `lookup` keeps the write lock of the first free
//! bucket while it scans on, and the scan wraps around the table: two scans that meet at the wrap
//! point lock the same buckets in opposite orders and deadlock. After ~20 minutes on the Ultra96
//! every `openat` into xhcid hung forever (control transfers, so lan75xxd's link thread, stopped).
//!
//! This map keeps one `RwLock<Option<V>>` per entry behind a `std` `HashMap`. The table lock is only
//! held for the lookup itself (never while an entry lock is taken or waited for), so there is no lock
//! nesting and no probing. The guards own the entry, so they keep the same borrow-free shape as
//! chashmap's.

use std::collections::HashMap;
use std::fmt;
use std::hash::Hash;
use std::marker::PhantomData;
use std::ops::{Deref, DerefMut};
use std::sync::{Arc, RwLock, RwLockReadGuard, RwLockWriteGuard};

type Slot<V> = Arc<RwLock<Option<V>>>;

pub struct CHashMap<K, V> {
    table: RwLock<HashMap<K, Slot<V>>>,
}

impl<K: Hash + Eq, V: 'static> CHashMap<K, V> {
    pub fn new() -> Self {
        Self { table: RwLock::new(HashMap::new()) }
    }

    pub fn with_capacity(cap: usize) -> Self {
        Self { table: RwLock::new(HashMap::with_capacity(cap)) }
    }

    fn slot(&self, key: &K) -> Option<Slot<V>> {
        let t = self.table.read().unwrap_or_else(|e| e.into_inner());
        t.get(key).cloned()
    }

    pub fn contains_key(&self, key: &K) -> bool {
        self.table.read().unwrap_or_else(|e| e.into_inner()).contains_key(key)
    }

    pub fn insert(&self, key: K, val: V) {
        let slot = Arc::new(RwLock::new(Some(val)));
        self.table.write().unwrap_or_else(|e| e.into_inner()).insert(key, slot);
    }

    pub fn get(&self, key: &K) -> Option<ReadGuard<'_, K, V>> {
        let slot = self.slot(key)?;
        // SAFETY: the guard borrows from `slot`, which the returned struct owns; the guard field is
        // declared before the Arc and so dropped first.
        let guard: RwLockReadGuard<'static, Option<V>> = unsafe {
            std::mem::transmute(slot.read().unwrap_or_else(|e| e.into_inner()))
        };
        if guard.is_none() {
            return None; // removed while we waited for the entry lock
        }
        Some(ReadGuard { guard, _slot: slot, _m: PhantomData })
    }

    pub fn get_mut(&self, key: &K) -> Option<WriteGuard<'_, K, V>> {
        let slot = self.slot(key)?;
        // SAFETY: as in `get`.
        let guard: RwLockWriteGuard<'static, Option<V>> = unsafe {
            std::mem::transmute(slot.write().unwrap_or_else(|e| e.into_inner()))
        };
        if guard.is_none() {
            return None;
        }
        Some(WriteGuard { guard, _slot: slot, _m: PhantomData })
    }

    /// Replace the entry with `f(old)`; `None` removes it (chashmap's `alter`).
    pub fn alter<F: FnOnce(Option<V>) -> Option<V>>(&self, key: K, f: F) {
        if let Some(slot) = self.slot(&key) {
            let mut g = slot.write().unwrap_or_else(|e| e.into_inner());
            let old = g.take();
            let had = old.is_some();
            match f(old) {
                Some(new) if had => *g = Some(new),
                Some(new) => {
                    drop(g);
                    self.insert(key, new);
                }
                None => {
                    drop(g);
                    let mut t = self.table.write().unwrap_or_else(|e| e.into_inner());
                    if t.get(&key).map_or(false, |s| Arc::ptr_eq(s, &slot)) {
                        t.remove(&key);
                    }
                }
            }
        } else if let Some(new) = f(None) {
            self.insert(key, new);
        }
    }

    /// Removes the entry and returns its value. Waits for guards on that entry, like chashmap did.
    pub fn remove(&self, key: &K) -> Option<V> {
        let slot = self.table.write().unwrap_or_else(|e| e.into_inner()).remove(key)?;
        let v = slot.write().unwrap_or_else(|e| e.into_inner()).take();
        v
    }

    /// Detach `key` from the table immediately and wait up to `timeout` for
    /// existing guards to drop. Uses `yield_now` to avoid timed kernel sleeps.
    pub fn remove_timeout(&self, key: &K, timeout: std::time::Duration) -> RemoveResult<V> {
        let Some(slot) = self.table.write().unwrap_or_else(|e| e.into_inner()).remove(key) else {
            return RemoveResult::Missing;
        };
        let deadline = std::time::Instant::now() + timeout;
        loop {
            match slot.try_write() {
                Ok(mut guard) => {
                    return match guard.take() {
                        Some(v) => RemoveResult::Removed(v),
                        None => RemoveResult::Missing,
                    };
                }
                Err(std::sync::TryLockError::Poisoned(e)) => {
                    return match e.into_inner().take() {
                        Some(v) => RemoveResult::Removed(v),
                        None => RemoveResult::Missing,
                    };
                }
                Err(std::sync::TryLockError::WouldBlock) => {
                    if std::time::Instant::now() >= deadline {
                        return RemoveResult::Busy;
                    }
                    std::thread::yield_now();
                }
            }
        }
    }
}

pub enum RemoveResult<V> {
    Removed(V),
    Missing,
    Busy,
}

pub struct ReadGuard<'a, K, V: 'static> {
    guard: RwLockReadGuard<'static, Option<V>>,
    _slot: Slot<V>,
    _m: PhantomData<&'a K>,
}

impl<'a, K, V: 'static> Deref for ReadGuard<'a, K, V> {
    type Target = V;
    fn deref(&self) -> &V {
        self.guard.as_ref().expect("entry checked at get")
    }
}

impl<'a, K, V: fmt::Debug + 'static> fmt::Debug for ReadGuard<'a, K, V> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&**self, f)
    }
}

pub struct WriteGuard<'a, K, V: 'static> {
    guard: RwLockWriteGuard<'static, Option<V>>,
    _slot: Slot<V>,
    _m: PhantomData<&'a K>,
}

impl<'a, K, V: 'static> Deref for WriteGuard<'a, K, V> {
    type Target = V;
    fn deref(&self) -> &V {
        self.guard.as_ref().expect("entry checked at get_mut")
    }
}

impl<'a, K, V: 'static> DerefMut for WriteGuard<'a, K, V> {
    fn deref_mut(&mut self) -> &mut V {
        self.guard.as_mut().expect("entry checked at get_mut")
    }
}

impl<'a, K, V: fmt::Debug + 'static> fmt::Debug for WriteGuard<'a, K, V> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&**self, f)
    }
}
