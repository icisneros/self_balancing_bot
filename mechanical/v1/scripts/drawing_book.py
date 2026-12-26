from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'common/drawing'))
from book import publish
names=['Assembly','Exploded view and BOM','Motor mount','Bottom enclosure',
       'Extended torso','Top cover','Joint sections','Fastener patterns','Assembly steps']
publish(sys.argv[1],'V1',names)
