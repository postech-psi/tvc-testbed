"""Loopback-only file server with byte-range support for precise MP4 seeking."""
import argparse
from io import BytesIO
import json
from http.server import SimpleHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote,urlsplit
import webbrowser

from verify_cleanup import local,ROOT


class Handler(SimpleHTTPRequestHandler):
    server_version='TVCVisualReview/1.0'
    def __init__(self,*args,**kwargs):
        self.byte_range=None
        super().__init__(*args,directory=str(ROOT),**kwargs)

    def send_head(self):
        request_path=unquote(urlsplit(self.path).path).lstrip('/')
        if request_path == 'api/videos':
            from video_catalog import build_library
            try:
                payload=json.dumps(build_library(),ensure_ascii=False,allow_nan=False).encode('utf-8')
            except (OSError,ValueError) as error:
                self.log_error('Video catalogue failed: %s',error)
                self.send_error(500,'Video catalogue could not be read');return None
            self.send_response(200)
            self.send_header('Content-Type','application/json; charset=utf-8')
            self.send_header('Content-Length',str(len(payload)))
            self.send_header('Cache-Control','no-store')
            self.end_headers();self.byte_range=(0,len(payload)-1)
            return BytesIO(payload)
        if not request_path:request_path='out/visual_review_20261028/index.html'
        try:path=local(request_path)
        except ValueError:self.send_error(403);return None
        if path.is_dir():path=local((path/'index.html').relative_to(ROOT).as_posix())
        if not path.is_file():self.send_error(404);return None
        size=path.stat().st_size;start=0;end=max(0,size-1);range_header=self.headers.get('Range')
        if range_header:
            try:
                unit,bounds=range_header.split('=',1)
                if unit!='bytes' or ',' in bounds:raise ValueError()
                lo,hi=bounds.split('-',1)
                if not lo:start=max(0,size-int(hi))
                else:start=int(lo)
                if hi and lo:end=min(size-1,int(hi))
                if start>=size or start>end or start<0:raise ValueError()
            except ValueError:
                self.send_response(416);self.send_header('Content-Range',f'bytes */{size}');self.end_headers();return None
        self.send_response(206 if range_header else 200)
        self.send_header('Content-Type',self.guess_type(str(path)))
        self.send_header('Content-Length',str(end-start+1 if size else 0))
        self.send_header('Accept-Ranges','bytes')
        self.send_header('Cache-Control','no-cache')
        if range_header:self.send_header('Content-Range',f'bytes {start}-{end}/{size}')
        self.end_headers();f=path.open('rb');f.seek(start);self.byte_range=(start,end);return f

    def copyfile(self,source,outputfile):
        remaining=self.byte_range[1]-self.byte_range[0]+1
        try:
            while remaining>0:
                chunk=source.read(min(1024*256,remaining))
                if not chunk:break
                outputfile.write(chunk);remaining-=len(chunk)
        except (BrokenPipeError,ConnectionResetError,ConnectionAbortedError):pass


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=8874);p.add_argument('--open',action='store_true');a=p.parse_args()
    url=f'http://127.0.0.1:{a.port}/out/visual_review_20261028/index.html'
    try:server=ThreadingHTTPServer(('127.0.0.1',a.port),Handler)
    except OSError:
        # A launcher can reuse this task's already-running local viewer.
        from urllib.request import urlopen
        if a.open:
            with urlopen(url,timeout=2) as response:
                if 'TVCVisualReview/1.0' not in response.headers.get('Server',''):raise
            webbrowser.open(url);return
        raise
    print(url,flush=True)
    if a.open:webbrowser.open(url)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close()


if __name__=='__main__':main()
