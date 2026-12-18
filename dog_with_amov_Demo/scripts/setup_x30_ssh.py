import getpass
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from web_console.ssh_bridge import setup_ssh_key

if __name__ == "__main__":
    setup_ssh_key(
        input("X30 IP [192.168.1.106] ") or "192.168.1.106", input("User [ysc] ") or "ysc", getpass.getpass()
    )
    print("SSH OK")
