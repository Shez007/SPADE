import importlib.util
import pathlib
import time
import unittest
from unittest.mock import MagicMock, patch

spec=importlib.util.spec_from_file_location("spade_edge",pathlib.Path(__file__).with_name("spade_edge.py"))
edge_module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(edge_module)

class EdgeTests(unittest.TestCase):
    def test_confirmed_follow_needs_a_person(self):
        e=edge_module.Edge()
        e.inhibited=False
        e.transport=MagicMock()
        e.put("safety",{"armed":True,"capabilities":["follow"]})
        job={"id":"follow","action":"follow","expires":int(time.time()*1000)+5000}
        with patch.object(e,"follow_visible",return_value=False):
            e.command(job)
            e.transport.send.assert_not_called()
        with patch.object(e,"follow_visible",return_value=True):
            e.command(job)
            e.transport.send.assert_called_once_with(job)

    def test_route_frame_and_expiry(self):
        b=edge_module.RosBridge.__new__(edge_module.RosBridge)
        b.edge=edge_module.Edge()
        b.edge.inhibited=False
        msg=MagicMock()
        msg.header.frame_id="map"
        msg.poses=[MagicMock(),MagicMock()]
        for i,ps in enumerate(msg.poses):
            ps.header.frame_id="map"
            ps.pose.position.x=i
            ps.pose.position.y=1
        b.route(msg)
        self.assertEqual(b.edge.snapshot()["route"],[[0,1],[1,1]])
        with patch.object(time,"monotonic",return_value=time.monotonic()+3):
            self.assertEqual(b.edge.snapshot()["route"],[])
        msg.header.frame_id="odom"
        b.route(msg)
        self.assertEqual(b.edge.snapshot()["route"],[])

    def test_readonly_node_and_real_scan(self):
        edge=edge_module.Edge()
        self.assertNotIn("dock",edge.snapshot()["capabilities"])
        edge.put("obstacle",.48)
        self.assertIn("scan room",edge.snapshot()["capabilities"])
        edge.command({"id":"sample","action":"scan room","expires":int(time.time()*1000)+12000})
        self.assertEqual(edge.confirmations[-1]["state"],"completed")
        self.assertIn("0.48",edge.confirmations[-1]["detail"])
    def test_supervisor_and_override(self):
        edge=edge_module.Edge()
        edge.transport=MagicMock()
        cmd={"id":"test","action":"dock","expires":int(time.time()*1000)+12000}
        edge.command(cmd)
        self.assertEqual(edge.confirmations[-1]["state"],"rejected")
        edge.put("safety",{"armed":True,"capabilities":["dock","stop"]})
        edge.reply({"locked":False,"guestMode":False,"overrideEpoch":0,"command":cmd})
        edge.transport.send.assert_called_with(cmd)
        edge.reply({"locked":True,"overrideEpoch":9})
        self.assertEqual(edge.transport.send.call_args.args[0]["action"],"stop")
        edge.command(cmd)
        self.assertEqual(edge.confirmations[-1]["state"],"rejected")
    def test_stop_without_supervisor_heartbeat(self):
        edge=edge_module.Edge()
        edge.transport=MagicMock()
        cmd={"id":"halt","action":"stop","expires":int(time.time()*1000)+5000}
        edge.command(cmd)
        edge.transport.cancel_nav.assert_called_once()
        edge.transport.send.assert_called_once_with(cmd)
        self.assertIn("halt",edge.pending)

    def test_expired_command(self):
        edge=edge_module.Edge()
        edge.command({"id":"old","action":"look","expires":1})
        self.assertEqual(edge.confirmations[-1]["detail"],"Intent expired")
    def test_voice_events_and_stop_cancels_listen(self):
        edge=edge_module.Edge()
        self.assertEqual(edge.snapshot()["voice"],{"seq":0,"id":-1})
        edge.on_voice(0x31)
        self.assertEqual(edge.snapshot()["voice"],{"seq":1,"id":0x31})
        edge.on_voice(0x09)
        self.assertTrue(edge.listen_cancel.is_set())
    def test_listen_sends_text_to_hub(self):
        edge=edge_module.Edge();edge.config={"url":"http://127.0.0.1:4327","token":"t"}
        sent={}
        with patch.object(edge_module,"beep"),patch.object(edge_module,"record",return_value=True),\
             patch.object(edge_module,"transcribe",return_value="what's on today"),\
             patch.object(edge_module,"post",side_effect=lambda url,route,body,token:sent.update(route=route,body=body)):
            edge.start_listen({"id":"L1","seconds":8},run_async=False)
        self.assertEqual(sent["route"],"heard")
        self.assertEqual(sent["body"],{"listen":"L1","text":"what's on today"})
    def test_listen_reports_missing_recogniser(self):
        edge=edge_module.Edge();edge.config={"url":"u","token":"t"};sent={}
        with patch.object(edge_module,"beep"),patch.object(edge_module,"record",return_value=True),\
             patch.object(edge_module,"transcribe",side_effect=RuntimeError("No speech recogniser on the Pi")),\
             patch.object(edge_module,"post",side_effect=lambda url,route,body,token:sent.update(body=body)):
            edge.start_listen({"id":"L2"},run_async=False)
        self.assertEqual(sent["body"]["text"],"");self.assertIn("recogniser",sent["body"]["error"])
    def test_ps3_eye_microphone_is_found(self):
        listing="**** List of CAPTURE Hardware Devices ****\ncard 0: Headphones [bcm2835 Headphones], device 0: x [x]\ncard 2: CameraB409241 [USB Camera-B4.09.24.1], device 0: USB Audio [USB Audio]\n"
        with patch.dict(edge_module.os.environ,{},clear=False):
            edge_module.os.environ.pop("SPADE_MIC",None)
            self.assertEqual(edge_module.find_mic(listing),"plughw:CARD=CameraB409241,DEV=0")
            self.assertEqual(edge_module.find_mic("card 0: Headphones [bcm2835], device 0: x [x]"),"default")
    def test_service_states(self):
        out="Id=spade-nav.service\nLoadState=loaded\nActiveState=active\n\nId=spade-voice.service\nLoadState=not-found\nActiveState=inactive\n\nId=spade-body.service\nLoadState=loaded\nActiveState=failed\n"
        self.assertEqual(edge_module.service_states(out),{"spade-nav":"active","spade-voice":"not-installed","spade-body":"failed"})
class BatteryTest(unittest.TestCase):
    def test_pack_voltage_to_percent(self):
        self.assertEqual(edge_module.battery_percent(8.4,2),100)
        self.assertEqual(edge_module.battery_percent(6.6,2),0)
        self.assertEqual(edge_module.battery_percent(7.6,2),55)
        self.assertIsNone(edge_module.battery_percent(12.6,2))
        self.assertEqual(edge_module.battery_percent(12.6),100)
        self.assertEqual(edge_module.battery_percent(9.38),0)
        self.assertEqual(edge_module.battery_percent(11.4),55)
        self.assertIsNone(edge_module.battery_percent(0,2))

class PumpTest(unittest.TestCase):
    def test_pushes_frames_until_hub_stops_watching(self):
        e=edge_module.Edge(False);e.config={"url":"http://hub","token":"t"};e.inhibited=False;e.put("camera",True)
        replies=iter([{"live":True},{"live":True},{"live":False}])
        with patch.object(e,"camera",return_value="AAAA"),patch.object(edge_module,"post",side_effect=lambda *a:next(replies)) as post:
            e.pump_until=time.monotonic()+5;e.pump_frames(fps=200)
        self.assertEqual(post.call_count,3);self.assertEqual(post.call_args[0][1],"frame-push")

class MapTest(unittest.TestCase):
    def test_grid_downsampled_and_compressed(self):
        import base64,zlib
        data=[-1]*100;data[0]=0;data[99]=100
        g=edge_module.encode_grid(10,10,data,0.05,-1.0,-2.0,max_cells=5)
        cells=zlib.decompress(base64.b64decode(g["data"]))
        self.assertEqual((g["w"],g["h"],g["res"]),(5,5,0.1));self.assertEqual(cells[0],1);self.assertEqual(cells[24],2);self.assertEqual(cells[12],0)
        self.assertIsNone(edge_module.encode_grid(0,0,[],0.05,0,0))

if __name__=="__main__":unittest.main()
