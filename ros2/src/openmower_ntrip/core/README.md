# NTRIP client

The transport, RTCM framer and client come from
[Oliver Walsh's NTRIP client at 3140d56](https://github.com/olliewalsh/ros_ntrip_client/tree/3140d56e3120aa4f7f701d8cc865bdb920282ad4).
These files depend on the C++ standard library, POSIX and OpenSSL. The OpenMower
node owns ROS 2 parameters, topics and lifecycle.

The upstream unit test in `../test/test_ntrip_client.cpp` waits for both the
timeout and asynchronous backoff notification before stopping the client.
Keep the [MIT license](LICENSE) when updating the sources.
