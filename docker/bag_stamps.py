"""Write the header stamp of every scan of a bag, in the order the MAD-ICP runner reads them."""
import argparse
from pathlib import Path

import natsort
from rosbags.highlevel import AnyReader


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag_dir", type=Path)
    parser.add_argument("topic")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    bags = natsort.natsorted(args.bag_dir.glob("*.bag"))
    with AnyReader(bags) as reader, args.output.open("w") as out:
        connections = [c for c in reader.connections if c.topic == args.topic]
        for connection, _, raw in reader.messages(connections=connections):
            stamp = reader.deserialize(raw, connection.msgtype).header.stamp
            out.write(f"{stamp.sec}.{stamp.nanosec:09d}\n")


if __name__ == "__main__":
    main()
