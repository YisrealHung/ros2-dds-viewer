"""
ros2-dds-viewer — Main Entry Point

Starts:
  1. HTTP server (serves frontend/ static files)
  2. WebSocket server (DDS ↔ Frontend)
  3. DDS Engine thread (CycloneDDS listener)
  4. DDS Publisher (outgoing ROS 2 commands)
  5. Auto-opens browser at http://127.0.0.1:8080

Usage:
    python main.py [--domain <ID>] [--ws-port <PORT>] [--http-port <PORT>]
"""

import sys
import os
import asyncio
import threading
import time
import argparse
import webbrowser
import subprocess
import ctypes
from pathlib import Path

# ── Path setup (Supports PyInstaller) ──────────────────────────────────────
if getattr(sys, 'frozen', False) and hasattr(sys, '_MEIPASS'):
    # When packaged by PyInstaller, the base directory is _MEIPASS
    BASE_DIR = Path(sys._MEIPASS) / "backend"
    FRONTEND_DIR = Path(sys._MEIPASS) / "frontend"
else:
    # Normal Python execution
    BASE_DIR = Path(__file__).parent
    FRONTEND_DIR = BASE_DIR.parent / "frontend"

sys.path.insert(0, str(BASE_DIR))

# ── HTTP Static File Server ───────────────────────────────────────────────────
from http.server import HTTPServer, SimpleHTTPRequestHandler
import functools

def make_http_handler(directory: Path):
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(directory), **kwargs)

        def log_message(self, format, *args):
            pass  # Suppress HTTP logs for cleanliness

        def end_headers(self):
            # CORS headers for local dev
            self.send_header("Cache-Control", "no-cache")
            super().end_headers()

    return Handler


def start_http_server(port: int, directory: Path):
    handler = make_http_handler(directory)
    server = HTTPServer(("127.0.0.1", port), handler)
    print(f"[HTTP] Serving frontend at http://127.0.0.1:{port}/")
    server.serve_forever()


# ── Firewall Auto-Setup (Windows) ─────────────────────────────────────────────
def auto_check_and_setup_firewall():
    if os.name != "nt":
        return
    try:
        cmd = 'netsh advfirewall firewall show rule name="ROS2_DDS_Viewer"'
        res = subprocess.run(cmd, capture_output=True, shell=True)
        if res.stdout and b"ROS2_DDS_Viewer" in res.stdout:
            return
        rule_cmd = (
            'netsh advfirewall firewall add rule name="ROS2_DDS_Viewer" '
            'dir=in action=allow protocol=UDP localport=7400-7600 & '
            'netsh advfirewall firewall add rule name="ROS2_DDS_Viewer_Out" '
            'dir=out action=allow protocol=UDP localport=7400-7600'
        )
        ctypes.windll.shell32.ShellExecuteW(None, "runas", "cmd.exe", f"/c {rule_cmd}", None, 0)
    except Exception as e:
        print(f"[Firewall] Note: {e}")


# ── Main ──────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="ros2-dds-viewer Backend")
    parser.add_argument("--domain", type=int, default=0, help="ROS_DOMAIN_ID (default: 0)")
    parser.add_argument("--ws-port", type=int, default=9090, help="WebSocket port (default: 9090)")
    parser.add_argument("--http-port", type=int, default=8080, help="HTTP port (default: 8080)")
    parser.add_argument("--no-browser", action="store_true", help="Don't auto-open browser")
    args = parser.parse_args()

    print("=" * 60)
    print("  ros2-dds-viewer — ROS 2 DDS Viewer (Frontend/Backend Edition)")
    print("=" * 60)

    # 1. Firewall
    auto_check_and_setup_firewall()

    # 2. HTTP server in background thread
    http_thread = threading.Thread(
        target=start_http_server,
        args=(args.http_port, FRONTEND_DIR),
        daemon=True
    )
    http_thread.start()

    # 3. DDS Engine + Publisher
    try:
        from dds_engine import DDSEngine, configure_dds
        from dds_publisher import DDSPublisher

        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)

        # Get local IPs
        import socket
        try:
            local_ips = socket.gethostbyname_ex(socket.gethostname())[2]
        except Exception:
            local_ips = []
        network_ips = ["auto"] + [ip for ip in local_ips if ip != "127.0.0.1"]

        def init_callback(network_ip, peer_ip):
            print(f"[Main] Configuring DDS with IP={network_ip}, Peer={peer_ip}")
            configure_dds(network_ip=network_ip, peer_ip=peer_ip)
            engine = DDSEngine(domain_id=args.domain, loop=loop)
            publisher = DDSPublisher(domain_id=args.domain)
            print(f"[Main] DDS Engine initialized on Domain {args.domain}")
            return engine, publisher

        # 4. WebSocket server
        from ws_server import WebSocketServer
        ws_srv = WebSocketServer(
            host="127.0.0.1",
            port=args.ws_port,
            init_callback=init_callback,
            network_ips=network_ips,
        )

        # 5. Open browser
        url = f"http://127.0.0.1:{args.http_port}/"
        if not args.no_browser:
            def _open_browser():
                time.sleep(1.5)
                webbrowser.open(url)
                print(f"[Main] Browser opened: {url}")
            threading.Thread(target=_open_browser, daemon=True).start()

        print(f"[Main] WebSocket server starting on ws://127.0.0.1:{args.ws_port}")
        print(f"[Main] Frontend at: {url}")
        print(f"[Main] Press Ctrl+C to stop")
        print("=" * 60)

        loop.run_until_complete(ws_srv.start())

    except ImportError as e:
        print(f"\n[Error] Import failed: {e}")
        print("Make sure CycloneDDS Python bindings are installed:")
        print("  pip install cyclonedds")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n[Main] Stopped by user.")
        sys.exit(0)


if __name__ == "__main__":
    main()
