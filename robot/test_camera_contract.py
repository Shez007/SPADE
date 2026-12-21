"""Exercise real HTTP handlers without requiring network or camera permissions."""
import importlib.util
import io
import json
import unittest
from unittest.mock import patch
from pathlib import Path

spec=importlib.util.spec_from_file_location('bridge',Path(__file__).with_name('camera_bridge.py'))
bridge=importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)

class Socket:
    def __init__(self,request):self.input=io.BytesIO(request);self.output=bytearray()
    def makefile(self,*_args,**_kwargs):return self.input
    def sendall(self,data):self.output.extend(data)

class ContractTest(unittest.TestCase):
    def request(self,path='/status',token=True,origin=None,method='GET'):
        headers={'Host':'localhost','Connection':'close'}
        if token:headers['Authorization']='Bearer test-only-camera-token'
        if origin:headers['Origin']=origin
        request=(f'{method} {path} HTTP/1.1\r\n'+''.join(f'{k}: {v}\r\n' for k,v in headers.items())+'\r\n').encode()
        socket=Socket(request)
        handler=bridge.create_handler(bridge.Camera(0),'test-only-camera-token')
        handler(socket,('127.0.0.1',0),None)
        head,body=bytes(socket.output).split(b'\r\n\r\n',1)
        status=int(head.split(b' ')[1])
        return status,head.decode(),body
    def test_person_requires_auth_and_fresh_frame(self):
        self.assertEqual(self.request('/person',token=False)[0],401)
        self.assertEqual(self.request('/person')[0],503)

    def test_capture_reopens_and_invalidates_cached_image(self):
        camera = bridge.Camera(0)
        calls = []
        def capture():
            calls.append(camera.jpeg)
            if len(calls)==1:
                camera.jpeg = b'old'
                raise OSError('camera disconnected')
            camera.running=False
        with patch.object(camera, 'capture_session', capture), patch.object(bridge.time,'sleep'):
            camera.loop()
        self.assertEqual(calls,[None,None])

    def test_authentication(self):self.assertEqual(self.request(token=False)[0],401)
    def test_truthful_status(self):
        status,_,body=self.request();self.assertEqual(status,200)
        data=json.loads(body);self.assertFalse(data['camera']);self.assertFalse(data['motion'])
        self.assertEqual(self.request('/frame.jpg')[0],503)
    def test_origins(self):
        self.assertEqual(self.request(origin='https://example.com')[0],403)
        status,head,_=self.request(origin='http://localhost:3035')
        self.assertEqual(status,200);self.assertIn('Access-Control-Allow-Origin: http://localhost:3035',head)
    def test_read_only(self):self.assertEqual(self.request('/drive',method='POST')[0],405)
    def test_preflight(self):self.assertEqual(self.request(origin='http://localhost:3035',method='OPTIONS')[0],204)

if __name__=='__main__':unittest.main()
