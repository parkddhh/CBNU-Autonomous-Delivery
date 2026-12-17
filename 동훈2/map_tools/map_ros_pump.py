"""Keep map ROS callbacks independent of Tk rendering, with serialized mutations."""
import threading


class MapRosPump:
    def __init__(self, node, executor):
        self.node = node
        self.executor = executor
        self.lock = threading.RLock()
        self.stopped = threading.Event()
        self.error = None
        self.thread = threading.Thread(target=self.run, name='map-ros', daemon=True)

    def start(self):
        self.executor.add_node(self.node)
        self.thread.start()

    def run(self):
        try:
            while not self.stopped.is_set():
                # GUI goal/return requests and ROS callbacks must never mutate
                # the mission concurrently. Drawing does not take this lock.
                with self.lock:
                    self.executor.spin_once(timeout_sec=.01)
                # Give a pending GUI request a chance to acquire the lock.
                self.stopped.wait(.001)
        except Exception as error:
            self.error = error
            self.stopped.set()
            # Do not send a synthetic heartbeat after executor failure.
            self.node.get_logger().error('Map ROS processing failed: '+str(error))

    def call(self, callback, *args):
        with self.lock:
            if self.error is not None:
                raise RuntimeError('Map ROS processing failed') from self.error
            return callback(*args)

    def close(self):
        self.stopped.set()
        self.executor.wake()
        self.thread.join()
        self.executor.remove_node(self.node)
        self.executor.shutdown()


def map_call(node, callback, *args):
    pump = getattr(node, '_ros_pump', None)
    return pump.call(callback, *args) if pump is not None else callback(*args)
