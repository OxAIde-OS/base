use std::collections::btree_map::{BTreeMap, Entry};

pub struct PortSet {
    from: u16,
    range: u16,
    next: u16,
    ports: BTreeMap<u16 /* port */, usize /* refcnt */>,
}

impl PortSet {
    pub fn new(from: u16, to: u16) -> Option<PortSet> {
        if from > to {
            return None;
        }
        Some(PortSet {
            from,
            range: to - from + 1,
            next: 0,
            ports: BTreeMap::new(),
        })
    }

    pub fn get_port(&mut self) -> Option<u16> {
        if self.ports.len() >= self.range as usize {
            return None;
        }

        // `ports` is keyed by the real port number (claim_port/acquire_port/release_port use it). It used to be keyed
        // by the offset from `from`, so release_port never found the entry of a port handed out here: every
        // ephemeral UDP/TCP port leaked (a long-running Servo exhausted the range after ~16k lookups/connections
        // and every new socket failed at once), and `next` wrapped at 65536 instead of at the range.
        for _ in 0..self.range {
            let offset = self.next;
            self.next = if offset + 1 >= self.range { 0 } else { offset + 1 };
            let port = self.from + offset;
            if let Entry::Vacant(entry) = self.ports.entry(port) {
                entry.insert(1);
                return Some(port);
            }
        }
        None
    }

    pub fn claim_port(&mut self, port: u16) -> bool {
        if let Entry::Vacant(entry) = self.ports.entry(port) {
            entry.insert(1);
            true
        } else {
            false
        }
    }

    pub fn acquire_port(&mut self, port: u16) {
        *self.ports.entry(port).or_insert(0) += 1;
    }

    pub fn release_port(&mut self, port: u16) {
        if let Entry::Occupied(mut entry) = self.ports.entry(port) {
            *entry.get_mut() -= 1;
            if *entry.get() == 0 {
                entry.remove();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::PortSet;

    #[test]
    fn released_ports_are_reusable() {
        let mut set = PortSet::new(49_152, 65_535).unwrap();
        for _ in 0..100_000 {
            let port = set.get_port().expect("range exhausted: ports leak");
            assert!((49_152..=65_535).contains(&port));
            set.release_port(port);
        }
    }

    #[test]
    fn exhausts_and_recovers() {
        let mut set = PortSet::new(10, 13).unwrap();
        let ports: Vec<_> = (0..4).map(|_| set.get_port().unwrap()).collect();
        assert_eq!(set.get_port(), None);
        set.release_port(ports[2]);
        assert_eq!(set.get_port(), Some(ports[2]));
    }
}
