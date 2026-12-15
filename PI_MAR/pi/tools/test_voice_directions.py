"""Run the managed conversation offline, replacing only audio, ASR and HTTP I/O."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mediassist.voice_chat import conversation, GOODBYE
from mediassist.voice_client import VoiceClient
from mediassist.voice_directions import FINISH, QUESTION, OFFER, utterances


class DirectionsTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.sid = str(uuid4())
        self.endpoint = str(uuid4())
        self.room = str(uuid4())
        self.session = dict(sessionId=str(uuid4()), robotId=str(uuid4()), mapId=str(uuid4()), mapAssetHash='a'*64,
                            state='READY', expiresAt='2099-01-01T00:00:00Z', initialization=dict(mode='GLOBAL', revision=1))
        self.catalog = dict(robotAvailable=True, workflowPrepared=True, workflowOwnsInvite=True,
            navigationSession=self.session, endpoints=[dict(endpointId=self.endpoint, roomId=self.room,
            directionsAvailable=True, endpointName='Xét nghiệm', mapId=self.session['mapId'])])
        self.route = dict(status='FOUND', endpointId=self.endpoint, destination='Xét nghiệm', totalDistanceCm=850,
            steps=[dict(direction='STRAIGHT',distanceCm=300), dict(direction='LEFT',distanceCm=200),
                   dict(direction='RIGHT',distanceCm=350)])
        self.walk = dict(speech_text='Chỉ đường', action=dict(kind='GIVE_DIRECTIONS',room_id=self.room,
                         destination_label='Xét nghiệm'), intent='DIRECTIONS_REQUEST', end_session=False)
        self.escort = dict(speech_text='Dẫn đi', action=dict(kind='NAVIGATE',endpoint_id=self.endpoint,
                           destination_label='Xét nghiệm'), intent='ESCORT_REQUEST', end_session=False)
        self.ai = SimpleNamespace(config={'actions_enabled':True},marker=Path(self.tmp.name)/'voice.json',
                                  health=Mock(return_value={'state':'READY'}),ask=Mock(return_value=self.walk))
        self.be = VoiceClient.__new__(VoiceClient)
        self.be.cfg = {'robot_id':self.session['robotId']}
        self.be.request = Mock(side_effect=self.request)
        self.history = Mock(state={'id':self.sid})
        self.routes = []
        self.moves = []

    def request(self, path, data=None, *args, **kwargs):
        if path.endswith('/directions'):
            self.assertEqual(path, '/api/v1/pi/voice/interactions/'+self.sid+'/directions')
            self.routes.append(json.loads(data))
            if isinstance(self.route,Exception):
                raise self.route
            value=self.route
        elif path.endswith('/navigation-destinations'):
            value=self.catalog
        elif path.endswith('/navigation-requests'):
            self.moves.append(json.loads(data))
            value={'serviceRequestId':str(uuid4())}
        else:
            raise AssertionError(path)
        return 200,{},json.dumps(value).encode()

    async def chat(self,*texts):
        self.listen=AsyncMock(side_effect=[b'pcm' if t else None for t in texts])
        self.say=AsyncMock()
        self.sleep=AsyncMock()
        with patch('mediassist.voice_chat.listen',self.listen), patch('mediassist.voice_chat.say',self.say), \
             patch('mediassist.voice_chat.SpeechPlayer'), patch('mediassist.voice_directions.asyncio.sleep',self.sleep), \
             patch('mediassist.voice_chat.transcribe',new=AsyncMock(side_effect=[t for t in texts if t])):
            dispatched=await conversation({'speech':{}},'unused',initial_catalog=self.catalog,history=self.history,
                                          ai_client=self.ai,be_client=self.be,max_turns=len(texts)+1)
        self.spoken=[c.args[1] for c in self.say.await_args_list]
        self.history.close.assert_called_once_with('COMPLETED')
        return dispatched

    async def test_yes_means_understood_and_never_moves(self):
        self.assertFalse(await self.chat('Phòng xét nghiệm','Có'))
        self.assertEqual(self.moves,[])
        self.assertEqual(self.spoken[-2:],[QUESTION,FINISH])
        self.assertIn('300 xăng-ti-mét. Rẽ trái, đi tiếp khoảng 200',self.spoken[1])
        self.assertIn('Rẽ phải, đi tiếp khoảng 350',self.spoken[1])
        self.assertEqual(self.routes,[dict(navigationSessionId=self.session['sessionId'],mapId=self.session['mapId'],
            mapAssetHash='a'*64,initializationRevision=1,roomId=self.room)])
        self.assertEqual(self.ai.ask.call_count,1)
        self.assertIn('300 xăng-ti-mét',self.history.record.call_args_list[0].args[1])

    async def test_repeats_slowly_then_waits_and_asks(self):
        self.assertFalse(await self.chat('Đi lối nào','Chưa','Tôi biết rồi'))
        self.assertEqual(self.spoken.count(QUESTION),2)
        self.assertEqual(self.spoken[-1],FINISH)
        self.sleep.assert_awaited_once_with(3)
        self.assertEqual([c.args[1] for c in self.say.await_args_list if c.kwargs.get('slow')],[self.spoken[1]])
        self.assertEqual(self.moves,[])

    async def test_second_silence_completes(self):
        self.assertFalse(await self.chat('Đi lối nào',None,None))
        self.assertEqual(self.spoken[-3:],[QUESTION,QUESTION,GOODBYE])
        self.assertEqual([c.kwargs['start_timeout'] for c in self.listen.await_args_list][1:],[3,3])
        self.assertEqual(self.moves,[])

    async def test_only_consent_after_separate_offer_creates_job(self):
        self.assertTrue(await self.chat('Đi lối nào','chưa','không','vẫn chưa hiểu','có'))
        self.assertEqual(self.spoken.count(QUESTION),3)
        self.assertEqual(self.sleep.await_count,2)
        self.assertEqual(self.spoken[-1],OFFER)
        self.assertEqual(len(self.moves),1)
        self.assertEqual(self.moves[0]['endpointId'],self.endpoint)
        self.assertEqual(self.moves[0]['voiceInteractionId'],self.sid)

    async def test_decline_offer_finishes(self):
        self.assertFalse(await self.chat('Đi lối nào','chưa','nói lại đi','chưa','không'))
        self.assertEqual(self.spoken[-2:],[OFFER,FINISH])
        self.assertEqual(self.moves,[])

    async def test_escort_there_still_needs_confirmation(self):
        self.assertTrue(await self.chat('Đi lối nào','Dẫn tôi đến đó luôn đi','xác nhận'))
        self.assertEqual(self.spoken[-1],OFFER)
        self.assertEqual(len(self.moves),1)
        self.assertEqual(self.ai.ask.call_count,1)

    async def test_self_walk_replaces_offer_and_keeps_destination(self):
        self.ai.ask.return_value=self.escort
        self.assertFalse(await self.chat('Dẫn tôi đến phòng xét nghiệm','Thôi, chỉ đường cho tôi tự đi','có'))
        self.assertEqual(self.spoken[-2:],[QUESTION,FINISH])
        self.assertEqual(self.routes[0]['endpointId'],self.endpoint)
        self.assertEqual(self.moves,[])

    async def test_new_destination_replaces_old(self):
        new=str(uuid4())
        self.ai.ask.side_effect=[self.walk,dict(self.walk,action=dict(kind='GIVE_DIRECTIONS',room_id=new))]
        self.assertFalse(await self.chat('Xét nghiệm','Phòng khác ở đâu?','cảm ơn'))
        self.assertEqual([r['roomId'] for r in self.routes],[self.room,new])
        self.assertEqual(self.moves,[])

    async def test_reject_escort_and_ask_for_a_different_room_in_the_same_turn(self):
        self.ai.ask.side_effect=[self.escort,self.walk]
        self.assertFalse(await self.chat('Dẫn tôi đến nhà thuốc',
                                         'Không cần dẫn, chỉ đường đến phòng xét nghiệm','Tôi hiểu rồi'))
        self.assertEqual(self.spoken[-2:],[QUESTION,FINISH])
        self.assertEqual(self.routes[0]['roomId'],self.room)
        self.assertEqual(self.moves,[])

    async def test_disabled_escort_needs_no_workflow_to_speak(self):
        self.catalog['workflowPrepared']=False
        self.ai.config['actions_enabled']=False
        self.assertFalse(await self.chat('Xét nghiệm','Đã hiểu rồi'))
        self.assertEqual(self.spoken[-2:],[QUESTION,FINISH])
        self.assertEqual(self.moves,[])

    async def test_failure_never_asks_for_consent(self):
        self.route=TimeoutError()
        self.assertFalse(await self.chat('Xét nghiệm','tạm biệt'))
        self.assertIn('chưa thể tính đường',self.spoken[1])
        self.assertNotIn(QUESTION,self.spoken)
        self.assertEqual(self.moves,[])

    async def test_long_route_is_not_truncated(self):
        self.route['steps']*=20
        self.route['totalDistanceCm']*=20
        chunks=utterances(self.route)
        self.assertGreater(len(chunks),1)
        self.assertTrue(all(len(c)<=500 for c in chunks))
        self.assertEqual(' '.join(chunks).count('Rẽ phải'),20)
        self.assertTrue(chunks[-1].endswith('Xét nghiệm.'))

    async def test_preempted_by_sos_during_confirmation(self):
        self.ai.ask.side_effect=[self.walk,dict(intent='EMERGENCY_SOS',speech_text='Gọi nhân viên hỗ trợ.',end_session=False)]
        self.assertFalse(await self.chat('Xét nghiệm','Cứu tôi'))
        self.assertEqual(self.spoken[-1],'Gọi nhân viên hỗ trợ.')
        self.assertEqual(self.moves,[])

    async def test_map_change_during_repeat_discards_the_old_route(self):
        before=self.be.request.side_effect
        def change(*args,**kwargs):
            response=before(*args,**kwargs)
            self.route={'status':'MAP_CHANGED'}
            return response
        self.be.request.side_effect=change
        self.assertFalse(await self.chat('Xét nghiệm','Chưa','tạm biệt'))
        self.assertEqual(self.spoken.count(QUESTION),1)
        self.assertIn('thay đổi',self.spoken[-2])
        self.assertEqual(self.moves,[])

    async def test_already_there(self):
        self.route.update(status='AT_DESTINATION',steps=[],totalDistanceCm=0)
        self.assertFalse(await self.chat('Xét nghiệm'))
        self.assertIn('ngay Xét nghiệm',self.spoken[-1])
        self.assertEqual(self.moves,[])

    async def test_malformed_or_unreachable_route_is_not_spoken(self):
        self.route['steps'][-1]['direction']='UNKNOWN'
        self.assertFalse(await self.chat('Xét nghiệm','tạm biệt'))
        self.assertNotIn(QUESTION,self.spoken)
        self.assertNotIn('xăng-ti-mét',' '.join(self.spoken))
        self.assertEqual(self.moves,[])
