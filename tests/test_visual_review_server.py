"""Browser seeking needs exact HTTP byte ranges, not a complete-file response."""
import sys
import threading
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request,urlopen

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/analysis'))
from visual_review_server import Handler,ROOT,ThreadingHTTPServer


@pytest.fixture
def server():
    instance=ThreadingHTTPServer(('127.0.0.1',0),Handler)
    thread=threading.Thread(target=instance.serve_forever,daemon=True);thread.start()
    yield 'http://127.0.0.1:'+str(instance.server_address[1])+'/docs/GUIDE.md'
    instance.shutdown();instance.server_close();thread.join()


def test_seek_returns_only_the_requested_bytes(server):
    raw=(ROOT/'docs/GUIDE.md').read_bytes()
    with urlopen(Request(server,headers={'Range':'bytes=10-41'})) as r:
        assert r.status==206
        assert r.headers['Content-Range']==f'bytes 10-41/{len(raw)}'
        assert r.read()==raw[10:42]


def test_suffix_range_and_head_are_consistent(server):
    raw=(ROOT/'docs/GUIDE.md').read_bytes()
    with urlopen(Request(server,headers={'Range':'bytes=-25'})) as r:
        assert r.read()==raw[-25:]
    with urlopen(Request(server,method='HEAD',headers={'Range':'bytes=0-9'})) as r:
        assert r.headers['Content-Length']=='10'
        assert r.read()==b''


def test_unsatisfiable_range_is_rejected(server):
    with pytest.raises(HTTPError) as e:
        urlopen(Request(server,headers={'Range':'bytes=999999999-'}))
    assert e.value.code==416
