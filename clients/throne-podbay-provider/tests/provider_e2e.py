#!/usr/bin/env python3
"""Full provider on private UPC + fake native camera and deterministic vision worker.
Uses the actual generic Throne ownership helper. Never accesses live devices.
"""
import glob,json,os,pathlib,queue,socket,struct,subprocess,tempfile,threading,time
core=pathlib.Path(os.environ.get('THRONE_TEST_BINARY','/home/rob/throne/target/debug/throne'))
provider=pathlib.Path(os.environ.get('PODBAY_PROVIDER_TEST_BINARY','/mnt/bulk_data/podbay-build/demand-host-tests/debug/throne-podbay-provider'))
helper=os.environ.get('THRONE_CONTROL_TEST_BINARY','/home/rob/throne/target/debug/throne-control-client')
with tempfile.TemporaryDirectory(prefix='throne-provider-e2e-') as temporary:
    temp=pathlib.Path(temporary);root=temp/'upc';counter=temp/'inferences';choice=temp/'choice';choice.write_text('present')
    worker=temp/'vision';worker.write_text('''#!/usr/bin/python3
import json,sys,pathlib
counter=pathlib.Path('''+repr(str(counter))+''')
choice=pathlib.Path('''+repr(str(choice))+''')
while line:=sys.stdin.buffer.readline():
 h=json.loads(line);data=sys.stdin.buffer.read(h['width']*h['height']*2)
 assert len(data)==h['width']*h['height']*2
 with counter.open('a') as out:out.write(str(h['sequence'])+'\\n')
 state=choice.read_text()
 print(json.dumps(dict(schema='throne.vision-result.v1',sequence=h['sequence'],signals=[dict(kind=k,state=state,confidence=.9 if state=='present' else None) for k in ['person_detected','seat_occupied','facing_screen']])),flush=True)
''');worker.chmod(0o700)
    listener=socket.socket();listener.bind(('127.0.0.1',0));listener.listen();listener.settimeout(.2)
    controls=queue.Queue();failures=queue.Queue();stop=threading.Event();session=[];send_lock=threading.Lock();generation=0;epoch=1;captures=[]
    def send(event):
        with send_lock:session[0].sendall((json.dumps(dict(schema='podbay.event.v1',**event))+'\n').encode())
    def mode(enabled=False):send(dict(event='mode',effective='presence',applied='presence',generation=generation,applied_generation=generation,motion_enabled=enabled,fault=False))
    def handle(peer):
        nonlocal_dummy=None
        try:
            peer.settimeout(8);reader=peer.makefile('rb');first=reader.readline()
            if first==b'SESSION 1\n':
                session.append(peer);assert reader.readline()==b'REQUEST 10\n';controls.put('session')
                while command:=reader.readline():controls.put(command.decode().strip())
            else:
                assert first==f'LEASE 1 {epoch} {"ab"*16}\n'.encode(),first
                peer.sendall(b'OK LEASE\n');command=reader.readline().decode().split();assert command[0]=='SNAPSHOT',command
                sequence,width,height=map(int,command[1:]);captures.append(sequence)
                h=bytearray(64);h[:4]=b'OTH1';struct.pack_into('<HHIIQQIIIIIIII',h,4,1,64,0,3,sequence,1000000*sequence,0,0,width,height,width*2,width*height*2,16,0)
                peer.sendall(h+struct.pack('<H',80)*(width*height))
        except Exception as error:
            if not stop.is_set():failures.put(error)
        finally:peer.close()
    def accept():
        while not stop.is_set():
            try:peer,_=listener.accept()
            except socket.timeout:continue
            except OSError:break
            threading.Thread(target=handle,args=(peer,),daemon=True).start()
    threading.Thread(target=accept,daemon=True).start()
    env=dict(os.environ,UPC_ROOT=str(root),UPC_ENABLED='true',UPC_SCOPE='seat:fixture',PRESENCE_PROVIDER_EXEC=str(provider),PRESENCE_PROVIDER_ARGS=json.dumps([f'127.0.0.1:{listener.getsockname()[1]}','fixture-camera']),PODBAY_CONTROL_EXEC=helper,PODBAY_VISION_EXEC=str(worker))
    with (temp/'core.log').open('w+') as log:
        process=subprocess.Popen([str(core)],env=env,stdout=log,stderr=log)
        def healthy():
            if not failures.empty():raise failures.get()
            if process.poll() is not None:log.seek(0);raise AssertionError(log.read())
        def command(expected):
            try:actual=controls.get(timeout=4)
            except queue.Empty:healthy();log.seek(0);raise AssertionError(log.read())
            assert actual==expected,(actual,expected)
        def observe(state,after=0):
            deadline=time.monotonic()+4
            while time.monotonic()<deadline:
                healthy()
                for path in glob.glob(str(root/'observations/*.json')):
                    event=json.loads(pathlib.Path(path).read_text())
                    if event['sequence']>after and any(s['kind']=='person_detected' and s['state']==state for s in event['signals']):return event
                time.sleep(.01)
            log.seek(0);raise AssertionError(f'did not observe {state}: '+log.read())
        def motion(sequence,state):send(dict(event='presence',generation=generation,sequence=sequence,sensor_timestamp_ns=sequence*100,scene_change=state,valid_for_ms=2000))
        def grant():
            global generation
            send(dict(event='lease_granted',session=1,epoch=epoch,credential='ab'*16))
            command('MODE presence');generation+=1;mode();command('MOTION ON');mode(True)
        try:
            command('session');grant();initial=observe('unknown')
            # A still scene after startup is checked with two frames for explicit evidence,
            # then never again while it stays still.
            choice.write_text('absent')
            motion(1,'absent');empty=observe('absent',initial['sequence']);assert len(captures)==1
            motion(2,'absent');empty=observe('absent',empty['sequence']);assert len(captures)==2
            motion(10,'absent');time.sleep(.15);healthy();assert len(captures)==2
            choice.write_text('present')
            motion(11,'present');first=observe('present',empty['sequence']);assert len(captures)==3
            assert first['camera_evidence'][0]['camera_id']=='fixture-camera'
            # Settle check: two quiet frames after the motion ends, then nothing.
            motion(12,'absent');second=observe('present',first['sequence']);assert len(captures)==4
            choice.write_text('unknown');previous=second['sequence']
            motion(13,'absent');previous=observe('unknown',previous)['sequence'];assert len(captures)==5
            # An inconclusive result is retried on later quiet frames, at most 5 times.
            for i in range(14,24):motion(i,'absent');time.sleep(.15)
            healthy();assert len(captures)==11,len(captures)
            # Revocation fences further capture and discards the old tracking state.
            send(dict(event='lease_revoked',session=1,epoch=epoch));previous=observe('unknown')['sequence']
            motion(24,'present');time.sleep(.1);assert len(captures)==11
            # A regrant checks the still scene once (fresh evidence, no remembered person).
            epoch+=1;grant();motion(1,'absent');time.sleep(.3);assert len(captures)==12
            choice.write_text('present');motion(2,'present');observe('present',previous);assert len(captures)==13
            with send_lock:session[0].sendall(b'{"schema":"wrong","event":"presence"}\n')
            assert process.wait(timeout=5)!=0
            descriptor=json.loads((root/'cameras/fixture-camera/descriptor.json').read_text());assert descriptor['present'] is False
            final=json.loads(pathlib.Path(glob.glob(str(root/'observations/*.json'))[0]).read_text());assert all(s['state']=='unknown' for s in final['signals'])
            print('PASS: standard-port lease, real UPC lock, motion-gated native inference, still-person tracking, settle checks, bounded inconclusive retries, unknown backoff, revoke/regrant fencing, source withdrawal')
        finally:
            stop.set();listener.close()
            for peer in session:
                try:peer.shutdown(socket.SHUT_RDWR)
                except OSError:pass
            if process.poll() is None:process.terminate();process.wait(timeout=5)
