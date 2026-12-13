//! Device-independent priority arbitration for Podbay control sessions.
//! Revocation is immediate; grants happen only after the hardware owner has
//! reached a quiescent boundary. Client application/type is deliberately absent.
use std::collections::BTreeMap;

pub type SessionId = u64;
pub type Priority = u16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lease {
    pub session: SessionId,
    pub epoch: u64,
}

#[derive(Clone, Copy, Debug)]
struct Request {
    priority: Priority,
    order: u64,
}

#[derive(Default, Debug)]
pub struct Arbiter {
    requests: BTreeMap<SessionId, Request>,
    holder: Option<Lease>,
    epoch: u64,
    order: u64,
}

impl Arbiter {
    /// Keep a preempted client's request queued so it can regain control later.
    /// Repeating the same request preserves FIFO position and never renews a lease.
    pub fn request(&mut self, session: SessionId, priority: Priority) -> Option<Lease> {
        if !self
            .requests
            .get(&session)
            .is_some_and(|r| r.priority == priority)
        {
            self.order = self.order.checked_add(1).expect("request order exhausted");
            self.requests.insert(
                session,
                Request {
                    priority,
                    order: self.order,
                },
            );
        }
        self.revoke_if_ineligible()
    }

    /// Explicit release/disconnect withdraws the request, unlike preemption.
    pub fn release(&mut self, session: SessionId) -> Option<Lease> {
        self.requests.remove(&session);
        self.revoke_if_ineligible()
    }

    fn candidate(&self) -> Option<SessionId> {
        self.requests
            .iter()
            .max_by(|(_, a), (_, b)| {
                a.priority
                    .cmp(&b.priority)
                    .then_with(|| b.order.cmp(&a.order))
            })
            .map(|(id, _)| *id)
    }

    fn revoke_if_ineligible(&mut self) -> Option<Lease> {
        if self
            .holder
            .is_some_and(|lease| Some(lease.session) != self.candidate())
        {
            self.holder.take()
        } else {
            None
        }
    }

    /// The hardware actor calls this only after old streams are interrupted and
    /// previously admitted sensor/control transactions have finished.
    pub fn grant_at_quiescent_boundary(&mut self) -> Option<Lease> {
        if self.holder.is_some() {
            return None;
        }
        let session = self.candidate()?;
        self.epoch = self.epoch.checked_add(1).expect("lease epoch exhausted");
        let lease = Lease {
            session,
            epoch: self.epoch,
        };
        self.holder = Some(lease);
        Some(lease)
    }

    pub fn holder(&self) -> Option<Lease> {
        self.holder
    }
    pub fn valid(&self, lease: Lease) -> bool {
        self.holder == Some(lease)
    }
    pub fn priority(&self, session: SessionId) -> Option<Priority> {
        self.requests.get(&session).map(|r| r.priority)
    }
    pub fn waiting(&self) -> bool {
        self.holder.is_none() && !self.requests.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn priority_preempts_without_granting_before_hardware_quiescence() {
        let mut a = Arbiter::default();
        assert_eq!(a.request(1, 10), None);
        let background = a.grant_at_quiescent_boundary().unwrap();
        assert_eq!(a.request(2, 100), Some(background));
        assert!(!a.valid(background));
        assert_eq!(a.holder(), None);
        assert!(a.waiting());
        let interactive = a.grant_at_quiescent_boundary().unwrap();
        assert_eq!(interactive.session, 2);
        assert!(interactive.epoch > background.epoch);
    }
    #[test]
    fn all_waiting_high_priority_clients_finish_before_background_returns() {
        let mut a = Arbiter::default();
        a.request(1, 10);
        let old = a.grant_at_quiescent_boundary().unwrap();
        a.request(2, 100);
        a.grant_at_quiescent_boundary().unwrap();
        assert_eq!(a.request(3, 100), None);
        a.release(2);
        assert_eq!(a.grant_at_quiescent_boundary().unwrap().session, 3);
        a.release(3);
        let resumed = a.grant_at_quiescent_boundary().unwrap();
        assert_eq!(resumed.session, 1);
        assert_ne!(resumed.epoch, old.epoch);
        assert!(!a.valid(old));
    }
    #[test]
    fn duplicate_requests_keep_fifo_and_release_withdraws_demand() {
        let mut a = Arbiter::default();
        a.request(8, 20);
        a.request(2, 20);
        a.request(8, 20);
        let first = a.grant_at_quiescent_boundary().unwrap();
        assert_eq!(first.session, 8);
        assert_eq!(a.request(8, 20), None);
        assert_eq!(a.grant_at_quiescent_boundary(), None);
        a.release(8);
        assert_eq!(a.grant_at_quiescent_boundary().unwrap().session, 2);
        a.release(2);
        assert!(!a.waiting());
        assert_eq!(a.grant_at_quiescent_boundary(), None);
    }
    #[test]
    fn queued_disconnect_and_priority_change_are_reconciled() {
        let mut a = Arbiter::default();
        a.request(1, 50);
        let first = a.grant_at_quiescent_boundary().unwrap();
        a.request(2, 20);
        a.request(3, 20);
        a.release(2);
        assert_eq!(a.request(1, 5), Some(first));
        assert_eq!(a.grant_at_quiescent_boundary().unwrap().session, 3);
        assert_eq!(a.priority(2), None);
    }
}
