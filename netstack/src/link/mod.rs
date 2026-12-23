pub mod ethernet;
pub mod io;
pub mod loopback;

use std::rc::Rc;

use smoltcp::time::Instant;
use smoltcp::wire::{EthernetAddress, IpAddress, IpCidr};

/// Represent a link layer device (eth0, loopback...)
pub trait LinkDevice {
    /// Send the given packet to the machine with the `next_hop` ip address
    /// This method cannot fail so it's the implementor responsability
    /// to buffer packets which can't be sent immediatly or decide to
    /// drop them if necessary
    fn send(&mut self, next_hop: IpAddress, packet: &[u8], now: Instant);

    /// Returns None if nothing is received.
    /// Returns an Ip packet otherwise
    fn recv(&mut self, now: Instant) -> Option<&[u8]>;

    /// Returns the LinkDevice display name used to refer to it and for lookups
    fn name(&self) -> &Rc<str>;

    /// Returns wether this device have packets pending
    fn can_recv(&self) -> bool;

    /// Hand any packets queued by `send` to the device (end of a poll round).
    fn flush(&mut self) {}

    /// True for links whose packets come from a driver process over a scheme: every `recv()` is then a
    /// scheme round trip, so the router only reads them when an event says there is something (or on a
    /// periodic sweep). In-memory devices (loopback) are always read.
    fn is_remote(&self) -> bool {
        false
    }

    fn mac_address(&self) -> Option<EthernetAddress>;
    fn set_mac_address(&mut self, addr: EthernetAddress);

    fn ip_address(&self) -> Option<IpCidr>;
    fn set_ip_address(&mut self, addr: IpCidr);

    /// The device keeps failing reads or writes, or its driver stopped answering (gone or wedged): netstack drops
    /// it. The reason, if so.
    fn failure(&self) -> Option<String> {
        None
    }

    /// Ask the adapter's worker to re-read the link state (the result shows in `link_state` later).
    fn request_link(&self) {}

    /// Last link state the worker read: None = not yet, Some(None) = unusable, Some(Some(up)).
    fn link_state(&self) -> Option<Option<bool>> {
        None
    }
}

#[derive(Default)]
pub struct DeviceList {
    inner: Vec<Box<dyn LinkDevice>>,
}

impl DeviceList {
    pub fn push<T: LinkDevice + 'static>(&mut self, dev: T) {
        self.inner.push(Box::new(dev))
    }

    pub fn get(&self, device_name: &str) -> Option<&dyn LinkDevice> {
        self.inner
            .iter()
            .find(|dev| dev.name().as_ref() == device_name)
            .map(|device| device.as_ref())
    }

    pub fn get_mut(&mut self, device_name: &str) -> Option<&mut (dyn LinkDevice + 'static)> {
        self.inner
            .iter_mut()
            .find(|dev| dev.name().as_ref() == device_name)
            .map(|device| device.as_mut())
    }

    pub fn remove(&mut self, device_name: &str) -> Option<Box<dyn LinkDevice>> {
        let i = self
            .inner
            .iter()
            .position(|dev| dev.name().as_ref() == device_name)?;
        Some(self.inner.remove(i))
    }

    pub fn iter(&self) -> impl Iterator<Item = &(dyn LinkDevice + 'static)> {
        self.inner.iter().map(|b| b.as_ref())
    }

    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut (dyn LinkDevice + 'static)> {
        self.inner.iter_mut().map(|b| b.as_mut())
    }
}
