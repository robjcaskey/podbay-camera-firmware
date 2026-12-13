//! Standard-port sessions, priority arbitration and lease-fenced sockets.
//! Hardware changes belong to the single sensor actor, never a session reader.
use crate::{
    lease::{Arbiter, Lease},
    motion_budget::{Gate, Geometry},
};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{self, BufRead, BufReader, Read, Write},
    net::{Shutdown, TcpListener, TcpStream},
    os::fd::AsRawFd,
    sync::{
        atomic::{AtomicU64, AtomicUsize, Ordering},
        mpsc::SyncSender,
        Arc, Mutex, RwLock,
    },
    thread,
    time::{Duration, Instant},
};
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    None,
    Presence,
    SmartRoi,
}
impl Mode {
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Presence => "presence",
            Self::SmartRoi => "smart-roi",
        }
    }
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "none" => Some(Self::None),
            "presence" => Some(Self::Presence),
            "smart-roi" => Some(Self::SmartRoi),
            _ => None,
        }
    }
}
struct WireEvent {
    line: String,
    created: Instant,
}
impl WireEvent {
    fn new(line: String) -> Self {
        Self {
            line,
            created: Instant::now(),
        }
    }
    fn fresh_line(self) -> String {
        if !self.line.contains("\"event\":\"presence\"") {
            return self.line;
        }
        let age = self.created.elapsed().as_millis() as u64;
        if age >= 2000 {
            return "{\"schema\":\"podbay.event.v1\",\"event\":\"presence\",\"scene_change\":\"unknown\",\"valid_for_ms\":1}\n".into();
        }
        self.line.replace(
            "\"valid_for_ms\":2000",
            &format!("\"valid_for_ms\":{}", 2000 - age),
        )
    }
}
#[derive(Default)]
struct Peer {
    events: Option<SyncSender<WireEvent>>,
    socket: Option<TcpStream>,
}
#[derive(Default)]
struct State {
    sessions: BTreeMap<u64, Peer>,
    arbiter: Arbiter,
    credential: String,
    effective: Mode,
    applied: Mode,
    generation: u64,
    applied_generation: u64,
    fault: bool,
    bindings: BTreeMap<u64, (Lease, TcpStream)>,
    gate: Gate,
    geometry: Option<Geometry>,
    presence_geometry: Option<Geometry>,
    smart_geometry: Option<Geometry>,
    sample: Option<(u64, Vec<u8>, Instant)>,
    motion_revision: u64,
}
pub enum Event {
    Changed,
    Data(TcpStream, String, Binding),
}
pub struct Demand {
    state: Mutex<State>,
    next: AtomicU64,
    connections: AtomicUsize,
    events: SyncSender<Event>,
    /// Control transactions hold read access; sensor transitions hold write access.
    pub hardware: RwLock<()>,
}
/// Kept alive by a capture/control connection, including while queued in the actor.
/// Revocation closes all registered sockets; stale epochs never regain validity.
pub struct Binding {
    owner: Arc<Demand>,
    id: u64,
    lease: Lease,
}
impl Binding {
    pub fn valid(&self) -> bool {
        self.owner.state.lock().unwrap().arbiter.valid(self.lease)
    }
}
impl Drop for Binding {
    fn drop(&mut self) {
        self.owner.state.lock().unwrap().bindings.remove(&self.id);
    }
}
fn error(message: &str) -> String {
    format!("{{\"schema\":\"podbay.event.v1\",\"event\":\"error\",\"error\":\"{message}\"}}\n")
}
fn mode_event(s: &State) -> String {
    let sensor = s
        .geometry
        .map(|g| {
            format!(
                "{{\"width\":{},\"height\":{},\"fps_bound\":{}}}",
                g.width, g.height, g.fps
            )
        })
        .unwrap_or_else(|| "null".into());
    format!("{{\"schema\":\"podbay.event.v1\",\"event\":\"mode\",\"effective\":\"{}\",\"applied\":\"{}\",\"generation\":{},\"applied_generation\":{},\"motion_enabled\":{},\"fault\":{},\"sensor\":{sensor}}}\n",s.effective.name(),s.applied.name(),s.generation,s.applied_generation,s.gate.enabled(),s.fault)
}

fn send(peer: &Peer, message: String) {
    if let Some(tx) = &peer.events {
        if tx.try_send(WireEvent::new(message)).is_err() {
            if let Some(socket) = &peer.socket {
                let _ = socket.shutdown(Shutdown::Both);
            }
        }
    }
}
fn broadcast(s: &State, message: String) {
    for peer in s.sessions.values() {
        send(peer, message.clone());
    }
}
impl Demand {
    pub fn new(events: SyncSender<Event>) -> Arc<Self> {
        Arc::new(Self {
            state: Mutex::new(State::default()),
            next: AtomicU64::new(1),
            connections: AtomicUsize::new(0),
            events,
            hardware: RwLock::new(()),
        })
    }
    pub fn presets(&self, presence: Geometry, smart: Geometry) {
        let mut s = self.state.lock().unwrap();
        s.presence_geometry = Some(presence);
        s.smart_geometry = Some(smart);
    }
    pub fn snapshot(&self) -> (Mode, Mode, u64, bool) {
        let s = self.state.lock().unwrap();
        (s.effective, s.applied, s.generation, s.fault)
    }
    pub fn transition_pending(&self) -> bool {
        let s = self.state.lock().unwrap();
        s.effective != s.applied || s.generation != s.applied_generation
    }
    pub fn ready(&self) -> bool {
        let s = self.state.lock().unwrap();
        s.arbiter.holder().is_some()
            && s.effective != Mode::None
            && s.effective == s.applied
            && s.generation == s.applied_generation
            && !s.fault
    }
    pub fn applied(&self, mode: Mode, generation: u64, geometry: Option<Geometry>, fault: bool) {
        let mut s = self.state.lock().unwrap();
        s.applied = mode;
        s.applied_generation = generation;
        s.geometry = geometry;
        s.fault = fault;
        s.sample = None;
        broadcast(&s, mode_event(&s));
    }
    pub fn motion_revision(&self) -> u64 {
        self.state.lock().unwrap().motion_revision
    }
    pub fn motion_enabled(&self) -> bool {
        self.state.lock().unwrap().gate.enabled()
    }
    /// Caller holds the hardware write lock across validation and mutation.
    pub fn check_geometry(&self, geometry: Option<Geometry>) -> Result<(), String> {
        self.state
            .lock()
            .unwrap()
            .gate
            .check_transition(geometry)
            .map_err(str::to_owned)
    }
    pub fn geometry_applied(&self, geometry: Geometry) {
        let mut s = self.state.lock().unwrap();
        s.geometry = Some(geometry);
        s.sample = None;
        s.motion_revision += 1;
    }
    /// Exposure writes can change frame cadence without a named MODE change.
    /// Keep a conservative rate bound using the unchanged sensor line clock.
    pub fn exposure_changed(&self, previous: u16, next: u16) {
        let mut s = self.state.lock().unwrap();
        if let Some(geometry) = s.geometry.as_mut() {
            geometry.fps = if next == 0 {
                u32::MAX
            } else {
                (u64::from(geometry.fps) * u64::from(previous))
                    .div_ceil(u64::from(next))
                    .min(u64::from(u32::MAX)) as u32
            };
        }
    }
    pub fn presence(
        &self,
        generation: u64,
        revision: u64,
        report: String,
        sample: Option<(u64, Vec<u8>)>,
    ) {
        let mut s = self.state.lock().unwrap();
        if s.motion_revision == revision
            && s.gate.enabled()
            && s.arbiter.holder().is_some()
            && s.effective != Mode::None
            && s.effective == s.applied
            && s.generation == generation
            && s.applied_generation == generation
            && !s.fault
        {
            s.sample = sample.map(|(t, b)| (t, b, Instant::now()));
            broadcast(
                &s,
                report.replacen(
                    "\"event\":\"presence\",",
                    &format!("\"event\":\"presence\",\"generation\":{generation},"),
                    1,
                ),
            );
        }
    }
    fn wake(&self) {
        let _ = self.events.try_send(Event::Changed);
    }
    fn revoke(&self, s: &mut State, lease: Lease) {
        s.credential.clear();
        s.gate.reset_for_new_lease();
        s.sample = None;
        s.motion_revision += 1;
        s.effective = Mode::None;
        s.generation += 1;
        for (bound, socket) in s.bindings.values() {
            if *bound == lease {
                let _ = socket.shutdown(Shutdown::Both);
            }
        }
        if let Some(peer) = s.sessions.get(&lease.session) {
            send(peer,format!("{{\"schema\":\"podbay.event.v1\",\"event\":\"lease_revoked\",\"session\":{},\"epoch\":{}}}\n",lease.session,lease.epoch));
        }
        broadcast(s, mode_event(s));
    }
    pub fn needs_grant(&self) -> bool {
        self.state.lock().unwrap().arbiter.waiting()
    }
    /// Only the hardware actor calls this with write access, after suspending its
    /// graph and draining all prior capture and control transactions.
    pub fn grant_at_quiescent_boundary(&self) -> io::Result<()> {
        let mut entropy = [0u8; 16];
        File::open("/dev/urandom")?.read_exact(&mut entropy)?;
        let mut s = self.state.lock().unwrap();
        if s.applied != Mode::None || s.effective != Mode::None {
            return Err(io::Error::other("grant before sensor standby"));
        }
        if let Some(lease) = s.arbiter.grant_at_quiescent_boundary() {
            s.credential = entropy.iter().map(|b| format!("{b:02x}")).collect();
            s.gate.reset_for_new_lease();
            s.sample = None;
            let message=format!("{{\"schema\":\"podbay.event.v1\",\"event\":\"lease_granted\",\"session\":{},\"epoch\":{},\"credential\":\"{}\"}}\n",lease.session,lease.epoch,s.credential);
            if let Some(peer) = s.sessions.get(&lease.session) {
                send(peer, message);
            }
        }
        Ok(())
    }
    fn request(&self, id: u64, priority: Option<u16>) {
        let mut s = self.state.lock().unwrap();
        let revoked = match priority {
            Some(p) => s.arbiter.request(id, p),
            None => s.arbiter.release(id),
        };
        if let Some(lease) = revoked {
            self.revoke(&mut s, lease);
        }
        self.wake();
    }
    fn command(&self, id: u64, fields: &[&str]) -> String {
        match fields {
            ["REQUEST", priority] => match priority.parse::<u16>() {
                Ok(p) => {
                    self.request(id, Some(p));
                    return format!("{{\"schema\":\"podbay.event.v1\",\"event\":\"queued\",\"priority\":{p}}}\n");
                }
                Err(_) => return error("priority must be an unsigned 16-bit integer"),
            },
            ["RELEASE"] => {
                self.request(id, None);
                return self.status();
            }
            ["PING"] | ["MODE", "STATUS"] => return self.status(),
            _ => {}
        }
        // Never hold state while waiting for hardware. This also serializes motion
        // enablement with crop/frame-rate changes in the actor.
        let _hardware = self.hardware.write().unwrap();
        let mut s = self.state.lock().unwrap();
        if !s.arbiter.holder().is_some_and(|l| l.session == id) {
            return error("current control lease required");
        }
        match fields {
            ["MODE", mode] if Mode::parse(mode).is_some() => {
                let mode = Mode::parse(mode).unwrap();
                let geometry = match mode {
                    Mode::None => None,
                    Mode::Presence => s.presence_geometry,
                    Mode::SmartRoi => s.smart_geometry,
                };
                if mode != Mode::None && geometry.is_none() {
                    return error("mode geometry unavailable");
                }
                if let Err(e) = s.gate.check_transition(geometry) {
                    return error(e);
                }
                if s.gate.enabled() && mode != Mode::None && mode != s.applied {
                    return error("disable motion before changing sensor readout timing");
                }
                if mode == Mode::None {
                    s.gate.reset_for_new_lease();
                    s.motion_revision += 1;
                }
                if s.effective != mode || s.fault {
                    s.effective = mode;
                    s.generation += 1;
                    s.sample = None;
                    for (_, socket) in s.bindings.values() {
                        let _ = socket.shutdown(Shutdown::Both);
                    }
                    self.wake();
                    broadcast(&s, mode_event(&s));
                }
                mode_event(&s)
            }
            ["MOTION", action] if *action == "ON" || *action == "OFF" => {
                if *action == "ON"
                    && (s.applied != s.effective || s.applied_generation != s.generation || s.fault)
                {
                    return error("wait for applied sensor mode before enabling motion");
                }
                let geometry = s.geometry;
                if let Err(e) = s.gate.set_enabled(*action == "ON", geometry) {
                    return error(e);
                }
                s.sample = None;
                s.motion_revision += 1;
                self.wake();
                broadcast(&s, mode_event(&s));
                mode_event(&s)
            }
            _ => error("expected REQUEST priority, RELEASE, MODE mode, MOTION ON|OFF, or QUIT"),
        }
    }
    fn status(&self) -> String {
        mode_event(&self.state.lock().unwrap())
    }
    pub fn authenticate(
        self: &Arc<Self>,
        stream: &TcpStream,
        command: &str,
    ) -> io::Result<Binding> {
        let fields: Vec<_> = command.split_whitespace().collect();
        let ["LEASE", id, epoch, credential] = fields.as_slice() else {
            return Err(io::Error::other("LEASE prelude required"));
        };
        let lease = Lease {
            session: id
                .parse()
                .map_err(|_| io::Error::other("invalid session"))?,
            epoch: epoch
                .parse()
                .map_err(|_| io::Error::other("invalid epoch"))?,
        };
        let mut s = self.state.lock().unwrap();
        if !s.arbiter.valid(lease) || *credential != s.credential {
            return Err(io::Error::other("stale or invalid lease"));
        }
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        s.bindings.insert(id, (lease, stream.try_clone()?));
        Ok(Binding {
            owner: Arc::clone(self),
            id,
            lease,
        })
    }
    fn open(self: &Arc<Self>) -> Session {
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        self.state
            .lock()
            .unwrap()
            .sessions
            .insert(id, Peer::default());
        Session {
            owner: Arc::clone(self),
            id,
        }
    }
    fn admit(self: &Arc<Self>) -> Option<Connection> {
        self.connections
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |n| {
                (n < 32).then_some(n + 1)
            })
            .ok()
            .map(|_| Connection(Arc::clone(self)))
    }
}
struct Session {
    owner: Arc<Demand>,
    id: u64,
}
impl Drop for Session {
    fn drop(&mut self) {
        self.owner.request(self.id, None);
        self.owner.state.lock().unwrap().sessions.remove(&self.id);
    }
}
struct Connection(Arc<Demand>);
impl Drop for Connection {
    fn drop(&mut self) {
        self.0.connections.fetch_sub(1, Ordering::AcqRel);
    }
}
fn line(reader: &mut BufReader<TcpStream>) -> io::Result<Option<String>> {
    let mut line = String::new();
    let n = reader.take(513).read_line(&mut line)?;
    if n == 0 {
        return Ok(None);
    }
    if n > 512 || !line.ends_with('\n') {
        return Err(io::Error::other(
            "command exceeds 512 bytes or is incomplete",
        ));
    }
    Ok(Some(line))
}
fn keepalive(stream: &TcpStream) -> io::Result<()> {
    unsafe extern "C" {
        fn setsockopt(
            fd: i32,
            level: i32,
            name: i32,
            value: *const std::ffi::c_void,
            length: u32,
        ) -> i32;
    }
    for (level, name, value) in [(1, 9, 1i32), (6, 4, 15), (6, 5, 5), (6, 6, 3)] {
        if unsafe {
            setsockopt(
                stream.as_raw_fd(),
                level,
                name,
                (&value as *const i32).cast(),
                4,
            )
        } != 0
        {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}
pub fn serve_session(stream: TcpStream, demand: Arc<Demand>) -> io::Result<()> {
    keepalive(&stream)?;
    stream.set_read_timeout(None)?;
    stream.set_write_timeout(Some(Duration::from_secs(2)))?;
    let mut reader = BufReader::new(stream.try_clone()?);
    let session = demand.open();
    let (tx, rx) = std::sync::mpsc::sync_channel::<WireEvent>(8);
    {
        let mut state = demand.state.lock().unwrap();
        let status = mode_event(&state);
        let peer = state.sessions.get_mut(&session.id).unwrap();
        peer.events = Some(tx.clone());
        peer.socket = Some(stream.try_clone()?);
        send(
            peer,
            format!(
                "{{\"schema\":\"podbay.event.v1\",\"event\":\"session\",\"session\":{}}}\n",
                session.id
            ),
        );
        send(peer, status);
    }
    let mut output = stream.try_clone()?;
    let writer = thread::Builder::new()
        .name("podbay-event-writer".into())
        .spawn(move || {
            while let Ok(event) = rx.recv() {
                if output.write_all(event.fresh_line().as_bytes()).is_err() {
                    let _ = output.shutdown(Shutdown::Both);
                    break;
                }
            }
        })?;
    let result = (|| -> io::Result<()> {
        while let Some(command) = line(&mut reader)? {
            let fields: Vec<_> = command.split_whitespace().collect();
            if fields == ["QUIT"] {
                break;
            }
            let reply = demand.command(session.id, &fields);
            tx.try_send(WireEvent::new(reply))
                .map_err(|_| io::Error::other("client is not consuming events"))?;
        }
        Ok(())
    })();
    let _ = stream.shutdown(Shutdown::Both);
    drop(session);
    drop(tx);
    let _ = writer.join();
    result
}
fn serve_data(mut stream: TcpStream, d: Arc<Demand>, version: u32) -> io::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(5)))?;
    stream.set_write_timeout(Some(Duration::from_secs(3)))?;
    // Capacity one is deliberate: SESSION and dispatch must not lose a pipelined
    // command buffered by this handshake reader.
    let mut reader = BufReader::with_capacity(1, stream.try_clone()?);
    let mut binding = None;
    while let Some(command) = line(&mut reader)? {
        match command.trim() {
            "VERSION"=>stream.write_all(format!("OK CUSTOM_CAMERA {version}\n").as_bytes())?,
            "SESSION_CAPS"=>stream.write_all(b"OK SESSION_CAPS 1 PRIORITY_U16 MOTION_MAX_PIXELS=3000000 MOTION_MAX_FPS=15 MOTION_MAX_PIXELS_PER_SECOND=45000000\n")?,
            "REGION_CAPS"=>stream.write_all(b"OK REGION_CAPS 1\n")?,
            "FRAME_META_CAPS"=>stream.write_all(crate::frame_meta::FRAME_META_CAPS.as_bytes())?,
            "SESSION 1" if binding.is_none()=>return serve_session(stream,d),
            "QUIT"=>return Ok(()),
            _ if command.starts_with("LEASE ") && binding.is_none()=>match d.authenticate(&stream,&command){Ok(lease)=>{binding=Some(lease);stream.write_all(b"OK LEASE\n")?;},Err(_)=>{stream.write_all(b"ERR stale or invalid lease\n")?;return Ok(());}},
            _=>{
                let Some(binding)=binding.take().filter(Binding::valid) else {stream.write_all(b"ERR current control lease required\n")?;return Ok(());};
                if command.trim()!="SHUTDOWN" && !d.ready(){stream.write_all(b"ERR wait for applied sensor mode\n")?;return Ok(());}
                if let Err(error)=d.events.try_send(Event::Data(stream,command,binding)) {if let Event::Data(mut stream,_,_)=match error{std::sync::mpsc::TrySendError::Full(e)|std::sync::mpsc::TrySendError::Disconnected(e)=>e}{let _=stream.write_all(b"ERR camera busy\n");}}
                return Ok(());
            }
        }
    }
    Ok(())
}
pub fn listen_data(listener: TcpListener, demand: Arc<Demand>, version: u32) -> io::Result<()> {
    for stream in listener.incoming() {
        let stream = stream?;
        let Some(slot) = demand.admit() else { continue };
        let d = Arc::clone(&demand);
        thread::Builder::new()
            .name("podbay-client".into())
            .spawn(move || {
                let _slot = slot;
                if let Err(e) = serve_data(stream, d, version) {
                    eprintln!("Podbay client ended: {e}");
                }
            })?;
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc::sync_channel;
    fn setup() -> Arc<Demand> {
        let (tx, _) = sync_channel(32);
        let d = Demand::new(tx);
        d.presets(
            Geometry {
                width: 2000,
                height: 1500,
                fps: 10,
            },
            Geometry {
                width: 8000,
                height: 576,
                fps: 10,
            },
        );
        d
    }
    fn grant(d: &Demand) {
        let (_, _, g, _) = d.snapshot();
        d.applied(Mode::None, g, None, false);
        d.grant_at_quiescent_boundary().unwrap();
    }
    #[test]
    fn priority_does_not_select_sensor_mode_and_regrant_requires_new_mode() {
        let d = setup();
        let a = d.open();
        d.request(a.id, Some(10));
        grant(&d);
        assert_eq!(d.snapshot().0, Mode::None);
        d.command(a.id, &["MODE", "presence"]);
        assert_eq!(d.snapshot().0, Mode::Presence);
        let b = d.open();
        d.request(b.id, Some(100));
        assert_eq!(d.snapshot().0, Mode::None);
        assert!(!d.ready());
        grant(&d);
        drop(b);
        grant(&d);
        assert_eq!(d.snapshot().0, Mode::None);
        assert_eq!(
            d.state.lock().unwrap().arbiter.holder().unwrap().session,
            a.id
        );
    }
    #[test]
    fn older_applied_generation_does_not_claim_readiness() {
        let d = setup();
        let a = d.open();
        d.request(a.id, Some(1));
        grant(&d);
        d.command(a.id, &["MODE", "presence"]);
        let g = d.snapshot().2;
        d.command(a.id, &["MODE", "none"]);
        d.command(a.id, &["MODE", "presence"]);
        d.applied(
            Mode::Presence,
            g,
            Some(Geometry {
                width: 2000,
                height: 1500,
                fps: 10,
            }),
            false,
        );
        assert!(!d.ready());
        assert!(d.command(a.id, &["MOTION", "ON"]).contains("error"));
    }
    #[test]
    fn motion_admission_is_bidirectional_and_resets_on_preemption() {
        let d = setup();
        let a = d.open();
        d.request(a.id, Some(1));
        grant(&d);
        d.command(a.id, &["MODE", "presence"]);
        let g = d.snapshot().2;
        d.applied(
            Mode::Presence,
            g,
            Some(Geometry {
                width: 2000,
                height: 1500,
                fps: 10,
            }),
            false,
        );
        assert!(!d.command(a.id, &["MOTION", "ON"]).contains("error"));
        assert!(d.command(a.id, &["MODE", "smart-roi"]).contains("error"));
        assert_eq!(d.snapshot().0, Mode::Presence);
        let b = d.open();
        d.request(b.id, Some(2));
        assert!(!d.motion_enabled());
        grant(&d);
        assert!(!d.command(b.id, &["MODE", "smart-roi"]).contains("error"));
        let g = d.snapshot().2;
        d.applied(
            Mode::SmartRoi,
            g,
            Some(Geometry {
                width: 8000,
                height: 576,
                fps: 10,
            }),
            false,
        );
        assert!(d.command(b.id, &["MOTION", "ON"]).contains("error"));
    }
    #[test]
    fn revocation_closes_bound_socket_and_rejects_previous_epoch() {
        let d = setup();
        let a = d.open();
        d.request(a.id, Some(1));
        grant(&d);
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let mut client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let (server, _) = listener.accept().unwrap();
        let auth = {
            let s = d.state.lock().unwrap();
            let lease = s.arbiter.holder().unwrap();
            format!("LEASE {} {} {}", lease.session, lease.epoch, s.credential)
        };
        let binding = d.authenticate(&server, &auth).unwrap();
        let b = d.open();
        d.request(b.id, Some(2));
        assert!(!binding.valid());
        assert_eq!(client.read(&mut [0]).unwrap(), 0);
        grant(&d);
        drop(b);
        grant(&d);
        assert!(d.authenticate(&server, &auth).is_err());
    }
    fn wire(d: Arc<Demand>) -> (TcpStream, thread::JoinHandle<()>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let client = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        client
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let (server, _) = listener.accept().unwrap();
        (
            client,
            thread::spawn(move || serve_data(server, d, 26).unwrap()),
        )
    }
    fn read_line(reader: &mut BufReader<TcpStream>) -> String {
        let mut s = String::new();
        reader.read_line(&mut s).unwrap();
        s
    }
    #[test]
    fn standard_port_pipelined_session_and_disconnect_withdraw_request() {
        let d = setup();
        let (mut client, server) = wire(Arc::clone(&d));
        client.write_all(b"SESSION 1\nREQUEST 10\n").unwrap();
        let mut reader = BufReader::new(client.try_clone().unwrap());
        assert!(read_line(&mut reader).contains("\"event\":\"session\""));
        assert!(read_line(&mut reader).contains("\"applied\":\"none\""));
        assert!(read_line(&mut reader).contains("\"event\":\"queued\""));
        assert!(d.needs_grant());
        assert_eq!(d.snapshot().0, Mode::None);
        grant(&d);
        assert!(read_line(&mut reader).contains("\"event\":\"mode\""));
        assert!(read_line(&mut reader).contains("\"event\":\"lease_granted\""));
        client.write_all(b"MODE presence\n").unwrap();
        assert!(read_line(&mut reader).contains("\"effective\":\"presence\""));
        drop(reader);
        drop(client);
        server.join().unwrap();
        assert_eq!(d.snapshot().0, Mode::None);
        assert!(!d.needs_grant());
    }
    #[test]
    fn data_endpoint_refuses_unleased_shutdown_and_dispatches_authenticated_command() {
        let (tx, rx) = sync_channel(32);
        let d = Demand::new(tx);
        let (mut client, server) = wire(Arc::clone(&d));
        client.write_all(b"SHUTDOWN\n").unwrap();
        assert!(read_line(&mut BufReader::new(client)).starts_with("ERR "));
        server.join().unwrap();
        assert!(rx.try_recv().is_err());
        let session = d.open();
        d.request(session.id, Some(65535));
        grant(&d);
        let auth = {
            let s = d.state.lock().unwrap();
            let l = s.arbiter.holder().unwrap();
            format!(
                "LEASE {} {} {}\nSHUTDOWN\n",
                l.session, l.epoch, s.credential
            )
        };
        let (mut client, server) = wire(Arc::clone(&d));
        client.write_all(auth.as_bytes()).unwrap();
        assert_eq!(read_line(&mut BufReader::new(client)), "OK LEASE\n");
        server.join().unwrap();
        assert!(matches!(rx.recv().unwrap(), Event::Changed));
        match rx.recv().unwrap() {
            Event::Data(_, command, binding) => {
                assert_eq!(command, "SHUTDOWN\n");
                assert!(binding.valid());
            }
            _ => panic!("missing authenticated dispatch"),
        }
    }
    #[test]
    fn mode_and_motion_settings_require_current_owner() {
        let d = setup();
        let a = d.open();
        let b = d.open();
        d.request(a.id, Some(100));
        grant(&d);
        d.request(b.id, Some(10));
        assert!(d.command(b.id, &["MODE", "presence"]).contains("error"));
        assert!(d.command(b.id, &["MOTION", "ON"]).contains("error"));
        assert_eq!(d.snapshot().0, Mode::None);
    }
    #[test]
    fn exposure_cadence_changes_cannot_bypass_motion_enable_limits() {
        let d = setup();
        let a = d.open();
        d.request(a.id, Some(1));
        grant(&d);
        d.command(a.id, &["MODE", "presence"]);
        let g = d.snapshot().2;
        d.applied(
            Mode::Presence,
            g,
            Some(Geometry {
                width: 2000,
                height: 1500,
                fps: 10,
            }),
            false,
        );
        d.exposure_changed(1000, 200);
        assert!(d.command(a.id, &["MOTION", "ON"]).contains("error"));
        d.exposure_changed(200, 1000);
        assert!(!d.command(a.id, &["MOTION", "ON"]).contains("error"));
        d.command(a.id, &["MODE", "none"]);
        assert!(!d.motion_enabled());
    }
}
