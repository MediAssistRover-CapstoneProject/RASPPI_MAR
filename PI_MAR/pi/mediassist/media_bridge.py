"""Optional supervised ROS-camera/WebRTC client. One publisher, bounded RAM, no recording."""
import argparse
import asyncio
import json
import logging
import os
import signal
import threading
import time
from uuid import UUID
from .media_runtime import (Reservation,configuration,use_media_packages,overlay_value,overlay_packet,
                            OVERLAY_TOPIC,OVERLAY_DATA_TOPIC)
from .media_client import MediaClient

OPEN={'CONNECTING','ACTIVE','RECONNECTING'}


def audio_index(devices,selection):
    if isinstance(selection,int):
        if any(d['index']==selection for d in devices):return selection
    elif selection!='auto':
        matched=[d for d in devices if selection.lower() in d['name'].lower()]
        if len(matched)==1:return matched[0]['index']
    else:
        matched=[d for d in devices if any(x in d['name'].lower() for x in ('usb','wonderecho'))]
        if len(matched)==1:return matched[0]['index']
    raise RuntimeError('MEDIA_AUDIO_DEVICE_AMBIGUOUS_OR_MISSING')


def validate_credentials(value,worker,session):
    if value.get('url','').rstrip('/')!=worker['media']['url'].rstrip('/'):
        raise RuntimeError('MEDIA_ORIGIN_MISMATCH')
    if value.get('room')!='mar-'+session or value.get('identity')!='robot-'+worker['robot_id']:
        raise RuntimeError('MEDIA_IDENTITY_MISMATCH')
    if value.get('session',{}).get('robotId')!=worker['robot_id'] or value['session'].get('sessionId')!=session:
        raise RuntimeError('MEDIA_SESSION_MISMATCH')
    if not isinstance(value.get('token'),str) or not 32<=len(value['token'])<=8192:
        raise RuntimeError('MEDIA_TOKEN_INVALID')
    if value.get('width')!=640 or value.get('height')!=480 or value.get('fps')!=15 or not 100000<=value.get('bitrate',0)<=1500000:
        raise RuntimeError('MEDIA_VIDEO_LIMITS_INVALID')
    return value


def monitoring_viewer(identity,session):
    if identity=='staff-'+str(session['staffAccountId']):return True
    if not isinstance(identity,str) or not identity.startswith('viewer-'):return False
    parts=identity.removeprefix('viewer-').split('-')
    if len(parts)!=10:return False
    try:
        UUID('-'.join(parts[:5]));UUID('-'.join(parts[5:]))
        return True
    except ValueError:return False


class CameraSource:
    def __init__(self,worker,hardware):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor,ExternalShutdownException
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        from nav_msgs.msg import Odometry
        self.String=String;self.holding=False;self.safety={};self.safety_at=0.;self.odom=None;self.odom_at=0.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('mediassist_media')
        self.publisher=self.node.create_publisher(String,'/mediassist/media_hold',10)
        self.node.create_subscription(String,'/mediassist/safety_state',self.safety_seen,10)
        self.node.create_subscription(Odometry,hardware['ros']['odom'],self.odom_seen,qos_profile_sensor_data)
        self.overlay_lock=threading.Lock();self.overlay=None;self.overlay_revision=0
        self.node.create_subscription(String,OVERLAY_TOPIC,self.overlay_seen,1)
        self.camera_settings = dict(worker['mapping']['camera'], sample_every_frame=True, source_max_age_sec=.75)
        self.preview = None
        self.frame_ready = None
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        def spin():
            try:self.executor.spin()
            except ExternalShutdownException:pass
            except Exception:logging.exception('MEDIA_ROS_RECEIVER_FAILED')
        self.thread=threading.Thread(target=spin,name='media_ros_latest',daemon=True);self.thread.start()

    def start_video(self):
        from .camera_preview import CameraPreview

        loop = asyncio.get_running_loop()
        ready = asyncio.Event()
        self.frame_ready = ready
        self.preview = CameraPreview(
            self, self.camera_settings, lambda: True,
            on_receive=lambda *_: loop.call_soon_threadsafe(ready.set),
        )

    def stop_video(self):
        preview, self.preview = self.preview, None
        self.frame_ready = None
        if preview is not None:
            self.node.destroy_subscription(preview.subscription)

    async def next_sample(self):
        self.frame_ready.clear()
        sample = self.preview.take_sample(.5)
        if sample is not None:
            return sample
        try:
            await asyncio.wait_for(self.frame_ready.wait(), .25)
        except asyncio.TimeoutError:
            return None
        return self.preview.take_sample(.5)

    def safety_seen(self,msg):
        try:self.safety=json.loads(msg.data);self.safety_at=time.monotonic()
        except (ValueError,TypeError):pass

    def overlay_seen(self,msg):
        try:
            if len(msg.data)>8192:raise ValueError('OVERLAY_TOO_LARGE')
            value=overlay_value(json.loads(msg.data))
            with self.overlay_lock:
                self.overlay=value;self.overlay_revision+=1
        except (ValueError,TypeError,KeyError) as error:
            if time.monotonic()>=getattr(self,'overlay_error_at',0.):
                detail=str(error)
                code=detail if isinstance(error,ValueError) and detail.isupper() and detail.replace('_','').isalpha() else type(error).__name__
                logging.info('MEDIA_OVERLAY_REJECTED code=%s',code)
                self.overlay_error_at=time.monotonic()+30.

    def latest_overlay(self):
        with self.overlay_lock:return self.overlay_revision,self.overlay

    def odom_seen(self,msg):
        v=msg.twist.twist;self.odom=(v.linear.x,v.linear.y,v.angular.z);self.odom_at=time.monotonic()

    def hold(self,active):
        self.holding=active
        self.publisher.publish(self.String(data=json.dumps(dict(active=active))))

    async def stopped(self):
        deadline=time.monotonic()+4;settled=None
        while time.monotonic()<deadline:
            self.hold(True)
            good=(time.monotonic()-self.safety_at<.5 and self.safety.get('reason')=='SOS_MEDIA_HOLD'
                  and self.safety.get('moving_command') is False
                  and time.monotonic()-self.odom_at<1. and self.odom is not None
                  and all(abs(v)<.025 for v in self.odom))
            if good:
                settled=settled or time.monotonic()
                if time.monotonic()-settled>=.3:return
            else:settled=None
            await asyncio.sleep(.05)
        raise RuntimeError('MEDIA_SAFETY_NOT_READY')

    async def release_hold(self):
        # Do not resume an old nonzero Nav2/manual command when an ASSIST ends.
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            command=self.safety.get('requested_velocity',[1.,1.,1.])
            if time.monotonic()-self.safety_at<.5 and len(command)==3 and all(abs(v)<.01 for v in command):
                self.hold(False);return
            self.hold(True);await asyncio.sleep(.1)
        logging.error('MEDIA_HOLD_REQUIRES_STACK_STOP: old velocity has not returned to zero')

    def close(self):
        import rclpy
        self.executor.shutdown(timeout_sec=2);self.thread.join(2);self.node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


class Bridge:
    def __init__(self,worker,hardware):
        self.worker=worker;self.options=configuration(worker);self.client=MediaClient(worker)
        self.source=CameraSource(worker,hardware);self.queue=asyncio.Queue(maxsize=1);self.call=None;self.current_id=None

    async def overlays(self,room,session):
        """Independent bounded data sender; failures cannot interrupt video/audio."""
        revision=-1;sequence=0;warning_at=0.;report_at=0.;sent=0
        while True:
            await asyncio.sleep(.25)
            current,value=self.source.latest_overlay()
            if current==revision or value is None:continue
            revision=current
            try:
                # A bridge process may rejoin the same room without a browser reload.
                sequence=max(sequence+1,int(time.time()*1000))
                payload=overlay_packet(value,session,sequence)
                await asyncio.wait_for(room.local_participant.publish_data(
                    payload,reliable=False,topic=OVERLAY_DATA_TOPIC),.2)
                sent+=1
                if time.monotonic()>=report_at:
                    logging.info('MEDIA_OVERLAY_HEALTH sent=%d boxes=%d',sent,len(value['detections']))
                    report_at=time.monotonic()+30.
            except asyncio.CancelledError:raise
            except Exception as error:
                # No replay queue: the next result supersedes a lost/old packet.
                if time.monotonic()>=warning_at:
                    detail=str(error)
                    code=detail if isinstance(error,ValueError) and detail.isupper() and detail.replace('_','').isalpha() else type(error).__name__
                    logging.info('MEDIA_OVERLAY_UNAVAILABLE code=%s',code)
                    warning_at=time.monotonic()+30.

    async def run(self):
        loop=asyncio.get_running_loop()
        listener=threading.Thread(target=self.client.listen,args=(loop,self.queue),name='media_https_events',daemon=True)
        listener.start()
        try:
            while True:
                await self.queue.get()
                try:
                    # Treat SSE as a wake-up. Read current committed state once, avoiding snapshot/event races.
                    current=await self.client.current();session=current.get('session') if current.get('enabled') else None
                    if (session and session.get('state') == 'RINGING' and session.get('mode') == 'ASSIST'
                            and session.get('incidentId')):
                        ringing = ('RINGING', session['sessionId'])
                        if self.current_id == ringing:
                            continue
                        if self.call is not None:
                            self.call.cancel()
                            await asyncio.gather(self.call, return_exceptions=True)
                        from .voice_sos import announce_sos_wait
                        self.current_id = ringing
                        self.call = asyncio.create_task(announce_sos_wait(self.worker.get('speech', {}), session['incidentId']))
                        continue
                    target=session.get('sessionId') if session and session.get('state') in OPEN else None
                    if target==self.current_id and self.call is not None and not self.call.done():continue
                    if self.call is not None:
                        self.call.cancel();await asyncio.gather(self.call,return_exceptions=True);self.call=None
                    self.current_id=target
                    if target:
                        UUID(target)
                        self.call=asyncio.create_task(self.connect(session),name='media-call')
                except asyncio.CancelledError:raise
                except Exception as e:
                    logging.warning('MEDIA_SESSION_RETRY code=%s',getattr(e,'code',type(e).__name__))
                    await asyncio.sleep(2)
                    if not self.queue.full():self.queue.put_nowait(True)
        finally:
            if self.call is not None:self.call.cancel();await asyncio.gather(self.call,return_exceptions=True)
            self.client.close();await asyncio.to_thread(listener.join,3);self.source.close()

    async def connect(self,session):
        from livekit import rtc
        from .audio_lock import AudioLock
        from .camera_preview import frame_pixels
        import cv2
        cv2.setNumThreads(1)
        sid=session['sessionId'];assist=session['mode']=='ASSIST'
        reservation=Reservation(sid) if assist else None
        room=rtc.Room();player=None;capture=None;video=None;pulse=None;audio_lock=None
        report_task = overlay_task = None
        audio_tasks=set()
        def spawn_audio(coro):
            task=asyncio.create_task(coro);audio_tasks.add(task)
            def done(t):
                audio_tasks.discard(t)
                if not t.cancelled() and t.exception():logging.warning('MEDIA_AUDIO_TRACK_FAILED')
            task.add_done_callback(done)
        async def reserve():
            while True:reservation.refresh();self.source.hold(True);await asyncio.sleep(.2)
        try:
            if assist:
                reservation.refresh();pulse=asyncio.create_task(reserve())
                await self.source.stopped()
                lock=AudioLock(priority=True);await asyncio.wait_for(lock.__aenter__(),5);audio_lock=lock
            credentials=validate_credentials(await self.client.credentials(sid),self.worker,sid)
            rtc_config=rtc.RtcConfiguration(ice_transport_type=rtc.IceTransportType.TRANSPORT_RELAY if self.options['force_relay'] else rtc.IceTransportType.TRANSPORT_ALL)
            @room.on('reconnecting')
            def reconnecting():logging.warning('MEDIA_RECONNECTING session=%s',sid)
            @room.on('track_subscribed')
            def subscribed(track,publication,participant):
                expected='staff-'+str(session['staffAccountId'])
                if assist and participant.identity==expected and track.kind==rtc.TrackKind.KIND_AUDIO and player:
                    spawn_audio(player.add_track(track))
            @room.on('track_unsubscribed')
            def unsubscribed(track,publication,participant):
                if player and track.kind==rtc.TrackKind.KIND_AUDIO:spawn_audio(player.remove_track(track))
            await asyncio.wait_for(room.connect(credentials['url'],credentials['token'],
                options=rtc.RoomOptions(auto_subscribe=True,rtc_config=rtc_config)),15)
            if assist:
                from livekit.rtc.media_devices import MediaDevices
                devices=MediaDevices(blocksize=480,num_channels=1)
                capture=devices.open_input(input_device=audio_index(devices.list_input_devices(),self.options['audio_input']),
                                           enable_aec=True,noise_suppression=True,queue_capacity=10)
                player=devices.open_output(output_device=audio_index(devices.list_output_devices(),self.options['audio_output']))
                await player.start()
                for participant in room.remote_participants.values():
                    if participant.identity=='staff-'+str(session['staffAccountId']):
                        for publication in participant.track_publications.values():
                            if publication.track and publication.track.kind==rtc.TrackKind.KIND_AUDIO:await player.add_track(publication.track)
                audio=rtc.LocalAudioTrack.create_audio_track('patient-microphone',capture.source)
                await room.local_participant.publish_track(audio,rtc.TrackPublishOptions(source=rtc.TrackSource.SOURCE_MICROPHONE))
            width, height, fps = (credentials[key] for key in ('width', 'height', 'fps'))
            video=rtc.VideoSource(width,height)
            track=rtc.LocalVideoTrack.create_video_track('robot-camera',video)
            await room.local_participant.publish_track(track,rtc.TrackPublishOptions(source=rtc.TrackSource.SOURCE_CAMERA,
                video_codec=rtc.VideoCodec.VP8,simulcast=False,video_encoding=rtc.VideoEncoding(max_bitrate=credentials['bitrate'],max_framerate=fps)))
            overlay_task=asyncio.create_task(self.overlays(room,sid),name='media-ai-overlay')

            def convert_frame(sample):
                pixels = frame_pixels(sample)
                if pixels.shape[:2] != (height, width):
                    pixels = cv2.resize(pixels, (width, height))
                if pixels.ndim == 2:
                    pixels = cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR)
                yuv = cv2.cvtColor(pixels, cv2.COLOR_BGR2YUV_I420)
                return memoryview(yuv).cast('B')

            self.source.start_video()
            logging.info('MEDIA_JOINED session=%s mode=%s',sid,session['mode'])
            report_at = 0.
            next_frame_at = last_frame = staff_seen = time.monotonic()
            frame_period = 1 / fps
            camera_warned = False
            deadline=time.monotonic()+max(1.,min(1800.,(parse_time(credentials['expiresAt'])-time.time())))
            while time.monotonic()<deadline:
                now = time.monotonic()
                present=(('staff-'+str(session['staffAccountId'])) in room.remote_participants if assist
                         else any(monitoring_viewer(identity,session) for identity in room.remote_participants))
                if present:staff_seen=now
                elif now-staff_seen>30:raise RuntimeError('MEDIA_STAFF_DISCONNECTED')
                if report_task is not None and report_task.done():
                    value = report_task.result()
                    report_task = None
                    if value.get('state') not in OPEN:
                        return
                if report_task is None and now >= report_at:
                    state='CONNECTED' if room.connection_state==rtc.ConnectionState.CONN_CONNECTED else 'RECONNECTING'
                    report_task = asyncio.create_task(self.client.report(sid, state))
                    report_at = now + 10
                if now < next_frame_at:
                    await asyncio.sleep(next_frame_at - now)
                sample = await self.source.next_sample()
                if sample:
                    next_frame_at = max(next_frame_at + frame_period, time.monotonic())
                    buffer = await asyncio.to_thread(convert_frame, sample)
                    video.capture_frame(rtc.VideoFrame(width, height, rtc.VideoBufferType.I420, buffer))
                    last_frame = time.monotonic()
                    camera_warned = False
                elif time.monotonic()-last_frame>15 and not camera_warned:
                    logging.warning('MEDIA_CAMERA_NO_FRAMES session=%s; audio remains available',sid);camera_warned=True
        except asyncio.CancelledError:raise
        except Exception as e:
            code=str(e) if str(e).startswith('MEDIA_') and len(str(e))<96 else 'MEDIA_JOIN_FAILED'
            logging.warning('MEDIA_CALL_FAILED session=%s code=%s',sid,code)
            try:await self.client.report(sid,'FAILED',code)
            except Exception:pass
        finally:
            self.source.stop_video()
            if overlay_task is not None:
                overlay_task.cancel()
                await asyncio.gather(overlay_task,return_exceptions=True)
            if report_task is not None:
                report_task.cancel()
                await asyncio.gather(report_task, return_exceptions=True)
            for task in list(audio_tasks):task.cancel()
            await asyncio.gather(*list(audio_tasks),return_exceptions=True)
            for resource in (capture,player,room,video):
                if resource:
                    try:await asyncio.wait_for(resource.disconnect() if resource is room else resource.aclose(),3)
                    except Exception:logging.warning('MEDIA_RESOURCE_CLOSE_FAILED')
            if audio_lock:await audio_lock.__aexit__(None,None,None)
            if pulse:pulse.cancel();await asyncio.gather(pulse,return_exceptions=True)
            if reservation:reservation.close();await self.source.release_hold()
            logging.info('MEDIA_LEFT session=%s',sid)


def parse_time(value):
    from datetime import datetime
    return datetime.fromisoformat(value.replace('Z','+00:00')).timestamp()


async def main_async(args):
    use_media_packages()
    from .media_runtime import bridge_lock
    from .worker_config import load
    worker,hardware=load(args.config)
    if not configuration(worker)['enabled']:raise RuntimeError('MEDIA_DISABLED')
    with bridge_lock():
        bridge=Bridge(worker,hardware);task=asyncio.create_task(bridge.run());loop=asyncio.get_running_loop()
        for sig in (signal.SIGINT,signal.SIGTERM):loop.add_signal_handler(sig,task.cancel)
        try:await task
        except asyncio.CancelledError:pass


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--config',required=True)
    args=parser.parse_args();logging.basicConfig(level=logging.INFO,format='%(asctime)s %(levelname)s %(message)s')
    try:os.nice(5)
    except (OSError,AttributeError):pass
    asyncio.run(main_async(args))


if __name__=='__main__':main()
