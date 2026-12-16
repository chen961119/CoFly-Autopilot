"""Explicit USB dashboard entry. Use verification/station.py for offline tests."""
from pathlib import Path
import sys
import tkinter as tk
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'ground_station'))
from hil_station import HilGroundStation

if __name__=='__main__':
    window=tk.Tk()
    station=HilGroundStation(window)
    window.mainloop()
