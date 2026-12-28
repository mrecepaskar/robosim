A patch for Gazebo's message library, gz-transport 13.7.1 (https://github.com/gazebosim/gz-transport, Apache-2.0).
`scripts/get_gz_transport.sh` fetches the source, applies it and builds; `scripts/package.sh` puts the result in the place of
Ubuntu's `libgz-transport13.so.13`. Everything else works with Ubuntu's library too.

What it is for: a subscriber tells a publisher once, in one UDP packet, that it is there. With twenty vehicles, all
programs announce their topics at once, more than the sockets have room for, and the system throws packets away. When this one is
lost, the publisher never sends: a motor that stands still for the whole flight. Changed, in `include/gz/transport/Discovery.hh`:

- the socket asks for 4 MB of room for packets that wait (the system may grant less: `net.core.rmem_max`);
- a publisher that is already known, and that tells of itself again, is answered again: at the 2nd, 4th, 8th... time.

`libgz-transport13-log` holds copies of the same template functions. So the class keeps its layout, and the library is linked with
`-Bsymbolic-functions`, otherwise a program that loads both would run the unpatched copies.

Measured, twenty planes thrown at once, one PX4 each: with Ubuntu's library 1, 1 and 2 of 20 motors stood still in three runs; with
this one none in five.
