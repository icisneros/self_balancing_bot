from pathlib import Path
import sys
from schedule import sheets
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'common/drawing'))
from book import publish
publish(sys.argv[1],'V2',sheets)
