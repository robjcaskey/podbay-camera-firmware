//! External full Podbay client. Motion gates host MediaPipe; Throne stays generic.
mod camera;
mod workers;
mod policy;
mod telemetry;
use serde_json::{json,Value};
use std::{io::{self,Write},net::SocketAddr,sync::mpsc,time::{Duration,Instant,SystemTime,UNIX_EPOCH}};
enum Event {Camera(Value,Instant),Control(Value),Heartbeat,Failed(String)}
fn now_ms()->u64{SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_millis() as u64}
fn emit(v:Value)->io::Result<()>{let mut out=io::stdout().lock();serde_json::to_writer(&mut out,&v)?;out.write_all(b"\n")?;out.flush()}
fn unknown()->Vec<Value>{["person_detected","seat_occupied","facing_screen"].iter().map(|k|json!({"kind":k,"state":"unknown"})).collect()}
fn publish(sequence:&mut u64,observed:u64,ttl:u64,mut signals:Vec<Value>,motion:&str)->io::Result<()> {
    *sequence+=1;signals.push(json!({"kind":"org.podbay.scene_change","state":motion}));
    emit(json!({"schema":"throne.provider.v1","event":"observation","sequence":*sequence,"observed_unix_ms":observed,"ttl_ms":ttl,"signals":signals}))
}
// Field drop order closes the remote session before releasing the host lock.
struct Ownership {remote:camera::Session,local:workers::Control}
fn run()->io::Result<()> {
    let args:Vec<_>=std::env::args().skip(1).collect();
    if args.len()!=2{return Err(io::Error::other("usage: throne-podbay-provider IP:DATA_PORT CAMERA_ID"));}
    let address:SocketAddr=args[0].parse().map_err(|_|io::Error::other("invalid camera address"))?;
    let control_port=address.port().checked_add(1).ok_or_else(||io::Error::other("invalid control port"))?;
    emit(json!({"schema":"throne.provider.v1","event":"hello","signals":["person_detected","seat_occupied","facing_screen","org.podbay.scene_change"],"device":{"camera_id":args[1],"transport":{"kind":"tcp","protocol":"podbay-raw-v1","host":address.ip().to_string(),"port":address.port(),"control_port":control_port,"session_version":1},"capabilities":["video","presence-events","priority-leases"]}}))?;
    let(tx,rx)=mpsc::sync_channel(32);
    let local=workers::Control::spawn(&args[1],tx.clone())?;
    let remote=camera::Session::connect(address,10,tx,|event| match event {
        camera::Event::Camera(value,received)=>Event::Camera(value,received),
        camera::Event::Heartbeat=>Event::Heartbeat,
        camera::Event::Failed(error)=>Event::Failed(error),
    })?;
    let mut ownership=Ownership{remote,local};
    let mut lease:Option<camera::Lease>=None;let mut standalone=false;let mut standalone_root=None;
    let mut focused=false;let mut mode_requested=false;let mut motion_requested=false;let mut ready=false;let mut generation=None;
    let mut gate=policy::Gate::default();let mut baseline=policy::MotionBaseline::default();let mut vision=None;let mut sequence=0;let mut frame_sequence=0;let mut last_timestamp=None;let mut last_motion_sequence=None;
    let mut diagnostics=telemetry::Telemetry::new();
    loop {
        diagnostics.tick(ready,gate.tracking());
        let event=rx.recv_timeout(Duration::from_secs(2)).unwrap_or(Event::Heartbeat);
        emit(json!({"schema":"throne.provider.v1","event":"heartbeat"}))?;
        match event {
            Event::Failed(error)=>return Err(io::Error::other(error)),
            Event::Heartbeat=>{},
            Event::Control(event)=>match event["event"].as_str(){
                Some("standalone")=>{standalone=true;standalone_root=Some(std::path::PathBuf::from(event["detail"]["runtime_root"].as_str().ok_or_else(||io::Error::other("missing standalone runtime path"))?));},
                Some("acquired")=>{
                    let transport=&event["detail"]["transport"];
                    if transport["kind"]!="tcp" || transport["protocol"]!="podbay-raw-v1" || transport["host"]!=address.ip().to_string() || transport["port"].as_u64()!=Some(u64::from(address.port())) || transport["control_port"].as_u64()!=Some(u64::from(control_port)){return Err(io::Error::other("Throne camera attachment does not match configured endpoints"));}
                },
                Some("yield")=>{
                    ready=false;mode_requested=false;motion_requested=false;gate.reset();
                    publish(&mut sequence,now_ms(),1000,unknown(),"unknown")?;
                    if lease.as_ref().is_some_and(|l|ownership.remote.valid(l)){ownership.remote.command("MODE none")?;}
                    ownership.local.command("RELEASE")?;
                    if lease.as_ref().is_some_and(|l|ownership.remote.valid(l)){ownership.local.command("ACQUIRE")?;}
                },
                Some("lost")=>return Err(io::Error::other("Throne control lease lost")),
                _=>{},
            },
            Event::Camera(event,received)=>match event["event"].as_str(){
                Some("lease_granted")=>{
                    let next=camera::Lease::parse(&event)?;
                    if !ownership.remote.valid(&next){continue;}
                    lease=Some(next);ready=false;mode_requested=false;motion_requested=false;generation=None;last_timestamp=None;last_motion_sequence=None;focused=false;gate.reset();
                    if !standalone{ownership.local.command("ACQUIRE")?;}
                },
                Some("lease_revoked")=>{
                    lease=None;ready=false;mode_requested=false;motion_requested=false;gate.reset();
                    publish(&mut sequence,now_ms(),1000,unknown(),"unknown")?;
                    if !standalone{ownership.local.command("RELEASE")?;}
                },
                Some("mode") if lease.as_ref().is_some_and(|l|ownership.remote.valid(l)) && ownership.local.owned()=>{
                    generation=event["generation"].as_u64();
                    let applied=mode_requested && generation.is_some() && event["applied_generation"].as_u64()==generation && event["effective"]=="presence" && event["applied"]=="presence" && event["fault"]==false;
                    ready=applied && event["motion_enabled"]==true;
                    if applied && !motion_requested {
                        let lease=lease.as_ref().unwrap();
                        if let Ok(crop)=std::env::var("PODBAY_PRESENCE_CROP") {
                            let fields=crop.split(',').map(str::parse::<u32>).collect::<Result<Vec<_>,_>>().map_err(|_|io::Error::other("crop must be x,y,width,height"))?;
                            if fields.len()!=4{return Err(io::Error::other("crop must be x,y,width,height"));}
                            let response=ownership.remote.configure(lease,&format!("SENSOR SET {} {} {} {} 4",fields[0],fields[1],fields[2],fields[3]))?;
                            if response.starts_with("ERR"){return Err(io::Error::other(response));}
                        }
                        if let Ok(focus)=std::env::var("PODBAY_PRESENCE_FOCUS") {
                            let focus=focus.parse::<u16>().ok().filter(|v|*v<=1023).ok_or_else(||io::Error::other("focus must be 0..1023"))?;
                            let response=ownership.remote.control(lease,&format!("FOCUS SET {focus}"))?;
                            if response.starts_with("ERR"){return Err(io::Error::other(response));}
                        }
                        ownership.remote.command("MOTION ON")?;motion_requested=true;
                    }
                    if !applied {gate.reset();publish(&mut sequence,now_ms(),1000,unknown(),"unknown")?;}
                },
                Some("presence") if ready && ownership.local.owned() && lease.as_ref().is_some_and(|l|ownership.remote.valid(l))=>{
                    let ttl=event["valid_for_ms"].as_u64().unwrap_or(0).min(2000).saturating_sub(received.elapsed().as_millis() as u64);
                    let source_sequence=event["sequence"].as_u64();
                    if event["generation"].as_u64()!=generation || ttl==0 || source_sequence.is_none() || last_motion_sequence.is_some_and(|s|source_sequence.unwrap()<=s){continue;}
                    last_motion_sequence=source_sequence;
                    let camera_motion=match event["scene_change"].as_str(){Some("present")=>"present",Some("absent")=>"absent",_=>"unknown"};
                    // Change the camera keeps reporting at a steady level (daylight noise,
                    // flicker) is ambient: published and gated as quiet.
                    let metrics=event["changed_fraction"].as_f64().zip(event["mean_abs_raw10"].as_f64()).filter(|(f,m)|f.is_finite() && m.is_finite());
                    let motion=if camera_motion=="unknown"{"unknown"}else if let Some((fraction,mean))=metrics{
                        match baseline.classify(camera_motion=="present",fraction,mean) {
                            policy::Motion::Change=>"present",
                            policy::Motion::Ambient=>{diagnostics.ambient(baseline.level());"absent"},
                            policy::Motion::Quiet=>"absent",
                        }
                    }else{camera_motion};
                    diagnostics.motion(motion);
                    if motion=="unknown"{gate.reset();publish(&mut sequence,now_ms(),ttl,unknown(),motion)?;continue;}
                    if !gate.should_infer(motion=="present"){diagnostics.skip();publish(&mut sequence,now_ms(),ttl,unknown(),motion)?;continue;}
                    frame_sequence+=1;
                    let current=lease.as_ref().unwrap();
                    if !focused && std::env::var("PODBAY_PRESENCE_AUTOFOCUS").is_ok_and(|v|v=="1" || v=="true") {
                        match ownership.remote.autofocus(current,&mut frame_sequence,||ownership.local.owned()) {
                            Ok(position)=>{focused=true;eprintln!("Podbay presence autofocus selected {position}");},
                            Err(_) if !ownership.remote.valid(current) || !ownership.local.owned()=>continue,
                            Err(error)=>return Err(error),
                        }
                    }
                    let observed=now_ms();let started=Instant::now();
                    let motion_ttl=event["valid_for_ms"].as_u64().unwrap_or(0).min(2000).saturating_sub(received.elapsed().as_millis() as u64);
                    let publication_motion=if motion_ttl>0 {motion}else{"unknown"};
                    let frame=match ownership.remote.snapshot(current,frame_sequence,500,375){Ok(f)=>f,Err(_) if !ownership.remote.valid(current) || !ownership.local.owned()=>continue,Err(e)=>return Err(e)};
                    if last_timestamp.is_some_and(|t|frame.timestamp<=t){return Err(io::Error::other("non-advancing camera snapshot"));}last_timestamp=Some(frame.timestamp);
                    if vision.is_none(){vision=Some(workers::Vision::spawn()?);}
                    let inference_started=Instant::now();
                    let mut signals=vision.as_mut().unwrap().infer(&frame)?;
                    diagnostics.inference(inference_started.elapsed().as_millis() as u64,signals.iter().any(|s|s["kind"]=="person_detected" && s["state"]=="present"),gate.tracking(),motion=="present",gate.bursting());
                    if std::env::var("PODBAY_SEAT_CONFIRMED").as_deref()!=Ok("true") {
                        for signal in &mut signals {if signal["kind"]=="seat_occupied" {*signal=json!({"kind":"seat_occupied","state":"unknown"});}}
                    }
                    if !ownership.local.owned() || !ownership.remote.valid(current){continue;}
                    let evidence_ttl=if motion_ttl>0 {1500u64.min(motion_ttl)}else{1500};
                    if started.elapsed().as_millis() as u64>=evidence_ttl {gate.reset();gate.inconclusive();publish(&mut sequence,now_ms(),1000,unknown(),"unknown")?;continue;}
                    match signals.iter().find(|s|s["kind"]=="person_detected").and_then(|s|s["state"].as_str()) {
                        Some("present")=>gate.result(true),Some("absent")=>gate.result(false),_=>gate.inconclusive(),
                    }
                    // Timestamp and TTL retain the capture/inference cost; evidence
                    // is never renewed merely because a process is alive.
                    publish(&mut sequence,observed,evidence_ttl,signals,publication_motion)?;
                },
                Some("error") if lease.as_ref().is_some_and(|l|ownership.remote.valid(l))=>return Err(io::Error::other("camera rejected provider command")),
                _=>{},
            },
        }
        if let Some(root)=&standalone_root {
            match std::fs::symlink_metadata(root) {Err(e) if e.kind()==io::ErrorKind::NotFound=>{},_=>return Err(io::Error::other("Throne runtime appeared without a host control lease"))}
        }
        if ownership.local.owned() && !mode_requested && lease.as_ref().is_some_and(|l|ownership.remote.valid(l)) {
            ownership.remote.command("MODE presence")?;mode_requested=true;
        }
    }
}
fn main(){if let Err(e)=run(){eprintln!("throne-podbay-provider: {e}");std::process::exit(1)}}
