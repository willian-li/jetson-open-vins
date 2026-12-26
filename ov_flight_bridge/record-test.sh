#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
d=$(mktemp -d record-test.XXXXXX)
echo "$d"
docker run --rm --network none --user 1000:1000 -e HOME=/tmp -v "$PWD:/work:ro" -v "$PWD/$d:/data" --entrypoint bash sha256:05e85a3f269f0ef65c67fcb3458a040755c096df9dfd18b4dcaeb0c328d4fbf3 -c '
set -e
source /opt/ros/humble/setup.bash
ros2 topic pub -r 10 /openvins/poseimu geometry_msgs/msg/PoseWithCovarianceStamped "{}" >/dev/null &
timeout -s INT 9 bash /work/record.sh || test $? = 124
ros2 bag info /data/bag
'
python3 - "$d" <<'PY'
import sqlite3,sys,pathlib
db=next(pathlib.Path(sys.argv[1],"bag").glob("*.db3"))
with sqlite3.connect(f"file:{db}?mode=ro",uri=True) as c:
    assert c.execute("pragma integrity_check").fetchone()==("ok",)
    assert c.execute("select count(*) from messages join topics on topics.id=topic_id where name='/openvins/poseimu'").fetchone()[0]>10
PY
