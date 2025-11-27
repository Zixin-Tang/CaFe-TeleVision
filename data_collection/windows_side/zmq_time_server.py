import threading
import time
import struct
import zmq

ServerIP = "192.168.10.30"
Port = 4000







class TimeZMQServer:
    def __init__(self, ip, port, timeout_ms=500):
        if ip is None:
            import socket
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            s.close()

        # ZMQ environment
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.REP)
        addr = f"tcp://{ip}:{port}"
        
        self._socket.bind(addr)
        print(f"Vision ZMQ Sever Binding to {addr}")

        self._stop_event = threading.Event()
        self._timout_message = f"Receive request timeout in Vision ZMQ Server"
        self.timeout_ms = timeout_ms

    def serve(self) -> None:
        """Serve the visual observation images over ZMQ."""
        self._socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)  # Set timeout to 300 (default) ms
        while not self._stop_event.is_set():
            try:
                # Wait for next request from client
                self._socket.recv_string()
                
                bytes_result = struct.pack('!d', time.time())
                
                self._socket.send(bytes_result)
                print("Sending time to the client")

            except zmq.Again:
                print(self._timout_message, end="\r")
                # Timeout occurred, check if the stop event is set
            except Exception as e:
                print(f"[Error] {e}")
                self.stop()

        print("Stop server")


    def stop(self) -> None:
        """Signal the server to stop serving."""
        print("Stop event is set")
        self._stop_event.set()




if __name__ == "__main__":
    server = TimeZMQServer(ServerIP, Port)
    server.serve()




# def precise_sleep(delay_sec):
#     start = time.perf_counter()
#     while time.perf_counter() - start < delay_sec:
#         pass

# def start_time_server():
#     sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    
#     try:
#         print("Time server is running")
#         while True:
#             last_time = time.time()
#             current_time = struct.pack('!d', last_time)
#             # print(int(1000 * last_time))
#             sock.sendto(current_time, (ClientIP, Port))
#             precise_sleep(0.0001)
#     except KeyboardInterrupt:
#         print("Stop time server...")

# if __name__ == "__main__":
#     start_time_server()