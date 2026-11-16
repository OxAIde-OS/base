use std::collections::BTreeSet;
use std::fmt::Display;
use std::rc::Rc;

use smoltcp::wire::{IpAddress, IpCidr};

#[derive(Debug)]
pub struct Rule {
    pub filter: IpCidr,
    pub via: Option<IpAddress>,
    pub dev: Rc<str>,
    pub src: IpAddress,
    /// Lower wins among rules with the same prefix length.
    pub metric: u32,
}

/// Default metric by interface kind: wired before Wi-Fi.
pub fn default_metric(dev: &str) -> u32 {
    if dev.starts_with("eth") {
        100
    } else if dev.starts_with("wlan") {
        600
    } else {
        0
    }
}

impl Rule {
    pub fn new(filter: IpCidr, via: Option<IpAddress>, dev: Rc<str>, src: IpAddress) -> Self {
        let metric = default_metric(&dev);
        Self {
            filter,
            via,
            dev,
            src,
            metric,
        }
    }

    pub fn with_metric(mut self, metric: u32) -> Self {
        self.metric = metric;
        self
    }
}

impl Display for Rule {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.filter.prefix_len() == 0 {
            write!(f, "default")?;
        } else {
            write!(f, "{} ", self.filter)?;
        }

        if let Some(via) = self.via {
            write!(f, " via {}", via)?;
        }

        write!(f, " dev {}", self.dev)?;
        write!(f, " src {}", self.src)?;
        write!(f, " metric {}", self.metric)?;

        Ok(())
    }
}

/// Routing rules plus the set of links that are down. Lookups prefer a
/// rule whose link is up, then the longest matching prefix, then the lowest
/// metric: with a default route per interface, traffic moves to the next
/// interface as soon as the preferred one loses its link (even for
/// addresses on the dead link's own subnet).
#[derive(Debug, Default)]
pub struct RouteTable {
    rules: Vec<Rule>,
    down: BTreeSet<Rc<str>>,
}

impl RouteTable {
    pub fn lookup_rule(&self, dst: &IpAddress) -> Option<&Rule> {
        self.rules
            .iter()
            .filter(|rule| rule.filter.contains_addr(dst))
            .min_by_key(|rule| {
                (
                    self.down.contains(&rule.dev),
                    std::cmp::Reverse(rule.filter.prefix_len()),
                    rule.metric,
                )
            })
    }

    /// The route for a packet from `src`: a rule through the interface
    /// that owns `src` while its link is up (replies and established
    /// connections stay on their interface), otherwise the best route.
    pub fn lookup_rule_from(&self, dst: &IpAddress, src: &IpAddress) -> Option<&Rule> {
        self.rules
            .iter()
            .filter(|rule| {
                rule.src == *src && !self.down.contains(&rule.dev) && rule.filter.contains_addr(dst)
            })
            .min_by_key(|rule| (std::cmp::Reverse(rule.filter.prefix_len()), rule.metric))
            .or_else(|| self.lookup_rule(dst))
    }

    /// Like `lookup_rule`, among the rules through `dev` only.
    pub fn lookup_rule_on(&self, dst: &IpAddress, dev: &str) -> Option<&Rule> {
        self.rules
            .iter()
            .filter(|rule| &*rule.dev == dev && rule.filter.contains_addr(dst))
            .max_by_key(|rule| rule.filter.prefix_len())
    }

    pub fn lookup_src_addr(&self, dst: &IpAddress) -> Option<IpAddress> {
        Some(self.lookup_rule(dst)?.src)
    }

    pub fn lookup_gateway(&self, dst: &IpAddress) -> Option<IpAddress> {
        self.lookup_rule(dst)?.via
    }

    pub fn lookup_device(&self, dst: &IpAddress) -> Option<Rc<str>> {
        Some(self.lookup_rule(dst)?.dev.clone())
    }

    /// Insert a rule; one with the same filter and device is replaced.
    pub fn insert_rule(&mut self, new_rule: Rule) {
        self.rules
            .retain(|rule| !(rule.filter == new_rule.filter && rule.dev == new_rule.dev));
        let i = match self
            .rules
            .binary_search_by_key(&new_rule.filter.prefix_len(), |rule| {
                rule.filter.prefix_len()
            }) {
            Ok(i) | Err(i) => i,
        };
        self.rules.insert(i, new_rule);
    }

    /// Remove the rules for `filter`, only those on `dev` if given.
    pub fn remove_rule(&mut self, filter: IpCidr, dev: Option<&str>) {
        self.rules
            .retain(|rule| !(rule.filter == filter && dev.map_or(true, |d| &*rule.dev == d)));
    }

    /// Remove every rule that sends through `dev` (the adapter is gone).
    pub fn remove_dev(&mut self, dev: &str) {
        self.rules.retain(|rule| &*rule.dev != dev);
        self.down.remove(dev);
    }

    pub fn set_link(&mut self, dev: &Rc<str>, up: bool) {
        if up {
            self.down.remove(dev);
        } else {
            self.down.insert(dev.clone());
        }
    }

    pub fn link_up(&self, dev: &str) -> bool {
        !self.down.contains(dev)
    }

    /// A device's address changed: rules that used the old one as their
    /// source now use the new one.
    pub fn change_src(&mut self, dev: &str, old_src: IpAddress, new_src: IpAddress) {
        for rule in self
            .rules
            .iter_mut()
            .filter(|rule| rule.src == old_src && &*rule.dev == dev)
        {
            rule.src = new_src;
        }
    }
}

impl Display for RouteTable {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        for rule in self.rules.iter() {
            write!(f, "{}", rule)?;
            if self.down.contains(&rule.dev) {
                write!(f, " linkdown")?;
            }
            writeln!(f)?;
        }

        Ok(())
    }
}
