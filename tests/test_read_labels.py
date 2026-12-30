import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from read_labels import read_labels

POSE = "<item><tx>{x}</tx><ty>2</ty><tz>-1.7</tz><rx>0</rx><ry>0</ry><rz>0.1</rz><state>2</state><occlusion>0</occlusion><truncation>0</truncation></item>"
XML = f"""<boost_serialization><tracklets><count>1</count><item_version>1</item_version>
<item><objectType>Car</objectType><h>1.5</h><w>1.8</w><l>4</l><first_frame>7</first_frame>
<poses><count>2</count>{POSE.format(x=10)}{POSE.format(x=11)}</poses><finished>1</finished></item>
</tracklets></boost_serialization>"""


class ReadLabels(unittest.TestCase):
    def test_frames_position_and_centre_height(self):
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "tracklet_labels.xml"
            file.write_text(XML)
            rows = read_labels(file)
        self.assertEqual([(r["frame"], r["x"]) for r in rows], [(7, 10.0), (8, 11.0)])
        self.assertEqual(rows[0]["class"], "Car")
        self.assertAlmostEqual(rows[0]["z"], -0.95)


if __name__ == "__main__":
    unittest.main()
