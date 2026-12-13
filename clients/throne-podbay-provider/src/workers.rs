//! Device-independent helper protocols. No dependency on a Throne checkout.
use serde_json::{Value,json};
use std::{io::{self,BufRead,BufReader,Read,Write},process::{Child,ChildStdin,Command,Stdio},sync::{Arc,atomic::{AtomicBool,Ordering},mpsc::{self,SyncSender}},thread,time::Duration};
use crate::{Event,camera::Frame};
struct ChildGuard(Child);
impl Drop for ChildGuard {fn drop(&mut self){let _=self.0.kill();let _=self.0.wait();}}
fn spawn(executable:&str,args:&[&str])->io::Result<(ChildGuard,ChildStdin,std::process::ChildStdout)> {
    let mut child=Command::new(executable).args(args).stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::inherit()).spawn()?;
    let stdin=child.stdin.take().ok_or_else(||io::Error::other("missing helper stdin"))?;
    let stdout=child.stdout.take().ok_or_else(||io::Error::other("missing helper stdout"))?;
    Ok((ChildGuard(child),stdin,stdout))
}
fn read_event(reader:&mut BufReader<std::process::ChildStdout>)->io::Result<Value> {
    let mut line=Vec::new();let n=Read::by_ref(reader).take(16385).read_until(b'\n',&mut line)?;
    if n==0 || n>16384 || line.last()!=Some(&b'\n'){return Err(io::Error::other("helper closed or sent invalid event"));}serde_json::from_slice(&line).map_err(io::Error::other)
}
pub struct Control {input:ChildStdin,_child:ChildGuard,pub valid:Arc<AtomicBool>}
impl Control {
    pub fn spawn(camera:&str,tx:SyncSender<Event>)->io::Result<Self> {
        let executable=std::env::var("PODBAY_CONTROL_EXEC").unwrap_or_else(|_|"throne-control-client".into());
        let(child,input,output)=spawn(&executable,&[camera])?;
        let valid=Arc::new(AtomicBool::new(false));let shared=Arc::clone(&valid);
        thread::spawn(move|| {
            let result=(||->io::Result<()> {let mut reader=BufReader::new(output);loop {
                let event=read_event(&mut reader)?;if event["schema"]!="throne.control-client.v1"{return Err(io::Error::other("unexpected control helper schema"));}
                match event["event"].as_str(){Some("acquired"|"standalone")=>shared.store(true,Ordering::Release),Some("yield"|"lost"|"released")=>shared.store(false,Ordering::Release),_=>{}}
                let standalone=event["event"]=="standalone";
                tx.try_send(Event::Control(event)).map_err(|_|io::Error::other("control event queue full"))?;
                if standalone{return Ok(());}
            }})();
            if let Err(error)=result{shared.store(false,Ordering::Release);let _=tx.send(Event::Failed(format!("control helper: {error}")));}
        });
        Ok(Self{input,_child:child,valid})
    }
    pub fn command(&mut self,command:&str)->io::Result<()> {writeln!(self.input,"{command}")?;self.input.flush()}
    pub fn owned(&self)->bool {self.valid.load(Ordering::Acquire)}
}
pub struct Vision {_child:ChildGuard,requests:mpsc::SyncSender<Frame>,results:mpsc::Receiver<io::Result<Value>>}
impl Vision {
    pub fn spawn()->io::Result<Self> {
        let executable=std::env::var("PODBAY_VISION_EXEC").unwrap_or_else(|_|"throne-vision-worker".into());
        let(child,mut input,output)=spawn(&executable,&[])?;
        let(tx,results)=mpsc::sync_channel(1);let(requests,frames)=mpsc::sync_channel::<Frame>(1);
        thread::spawn(move|| {
            let mut reader=BufReader::new(output);
            while let Ok(frame)=frames.recv() {
                let result=(||->io::Result<Value> {
                    serde_json::to_writer(&mut input,&json!({"schema":"throne.vision-frame.v1","sequence":frame.sequence,"width":frame.width,"height":frame.height,"format":"gray10le"}))?;
                    input.write_all(b"\n")?;input.write_all(&frame.pixels)?;input.flush()?;
                    read_event(&mut reader)
                })();
                let failed=result.is_err();if tx.send(result).is_err()||failed{break;}
            }
        });
        Ok(Self{_child:child,requests,results})
    }
    pub fn infer(&mut self,frame:&Frame)->io::Result<Vec<Value>> {
        // Bound the whole IPC operation, including a worker stuck before reading
        // its input pipe. Dropping this object kills the worker and unblocks IO.
        self.requests.try_send(frame.clone()).map_err(|_|io::Error::other("host inference is unavailable"))?;
        let event=self.results.recv_timeout(Duration::from_secs(2)).map_err(|_|io::Error::other("host inference deadline expired"))??;
        if event["schema"]!="throne.vision-result.v1" || event["sequence"].as_u64()!=Some(frame.sequence){return Err(io::Error::other("mismatched host inference result"));}
        let signals=event["signals"].as_array().filter(|s|s.len()>=3).ok_or_else(||io::Error::other("invalid host inference signals"))?;
        let core=&signals[..3];
        for (signal,kind) in core.iter().zip(["person_detected","seat_occupied","facing_screen"]) {
            if signal["kind"]!=kind || !matches!(signal["state"].as_str(),Some("present"|"absent"|"unknown")) || signal["confidence"].as_f64().is_some_and(|v|!v.is_finite() || !(0.0..=1.0).contains(&v)){return Err(io::Error::other("invalid host inference evidence"));}
        }
        // The provider advertises only the stable core signals. Workers may
        // append optional identity/debug evidence for side-band consumers.
        Ok(core.to_vec())
    }
}
