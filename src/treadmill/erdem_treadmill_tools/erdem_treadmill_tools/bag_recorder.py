"""`ros2 bag record` as a supervised subprocess (sysid, record_b).

* topics always with --topics (the deprecated positional form hung on the robot: no bag, SIGINT ignored)
* recorder output goes to <bag>.record.log next to the bag (not thrown away)
* start() waits until the bag directory exists; a recorder that does not start is killed and reported
* stop(): SIGINT, then SIGTERM, then SIGKILL after timeouts; then the bag is verified (metadata readable, message
  counts); a bag left without metadata by a hard kill is reindexed (`ros2 bag reindex`)
* watch_unpublished: topics that may have no publisher yet.  `ros2 bag record` leaves a topic without a publisher out of the bag, so an
  absent topic cannot be told from a wrong name; with these it is subscribed anyway and shows as 0 messages.  Without the best-effort
  override a best-effort publisher appearing later is incompatible and nothing is recorded (tested 2 Nov 2026).
"""
import os
import signal
import subprocess
import time

import yaml


class BagRecorder:
    def __init__(self, path, topics, log=print, watch_unpublished=()):
        self.path = path
        self.topics = list(topics)
        self.log = log
        self.proc = None
        self.logfile = None
        self.watch_unpublished = list(watch_unpublished)

    def command(self):
        cmd = ['ros2', 'bag', 'record', '-o', self.path, '--storage', 'mcap', '--topics'] + self.topics
        if self.watch_unpublished:
            cmd += ['--include-unpublished-topics', '--qos-profile-overrides-path', self.path + '.qos.yaml']
        return cmd

    def write_qos_overrides(self):
        with open(self.path + '.qos.yaml', 'w') as f:
            yaml.safe_dump({t: {'history': 'keep_last', 'depth': 10, 'reliability': 'best_effort', 'durability': 'volatile'}
                            for t in self.watch_unpublished}, f)

    def start(self, timeout=15.0):
        """True when the recorder runs and the bag directory exists."""
        self.logfile = open(self.path + '.record.log', 'w')
        if self.watch_unpublished:
            self.write_qos_overrides()
        self.proc = subprocess.Popen(self.command(),
                                     stdin=subprocess.DEVNULL, stdout=self.logfile, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.proc.poll() is not None:
                self.log(f'recorder exited at start (code {self.proc.returncode}); see {self.path}.record.log')
                return False
            if os.path.isdir(self.path):
                return True
            time.sleep(0.2)
        self.log(f'recorder did not create {self.path} within {timeout:.0f} s: stopping it')
        self.stop(verify=False)
        return False

    def _signal(self, sig):
        try:
            os.killpg(self.proc.pid, sig)
        except ProcessLookupError:
            pass

    def stop(self, verify=True, t_int=20.0, t_term=5.0):
        """Stop the recorder (SIGINT -> SIGTERM -> SIGKILL); returns the verified summary or None."""
        if self.proc is None:
            return None
        how = 'SIGINT'
        for sig, wait in ((signal.SIGINT, t_int), (signal.SIGTERM, t_term), (signal.SIGKILL, 5.0)):
            if self.proc.poll() is not None:
                break
            how = sig.name
            self._signal(sig)
            try:
                self.proc.wait(timeout=wait)
            except subprocess.TimeoutExpired:
                continue
        if how != 'SIGINT':
            self.log(f'recorder needed {how} to stop')
        if self.logfile:
            self.logfile.close()
        return self.verify() if verify else None

    def verify(self):
        """Message counts per topic from the closed bag (reindexed when metadata.yaml is missing), or None."""
        if not os.path.isdir(self.path):
            self.log(f'NO BAG: {self.path} was not created')
            return None
        if not os.path.exists(os.path.join(self.path, 'metadata.yaml')):
            self.log('metadata.yaml missing (recorder killed): reindexing')
            subprocess.run(['ros2', 'bag', 'reindex', self.path, '-s', 'mcap'], stdout=subprocess.DEVNULL,
                           stderr=subprocess.STDOUT, timeout=300)
        try:
            from rosbag2_py import Info
            info = Info().read_metadata(self.path, '')
        except Exception as e:                               # unreadable bag
            self.log(f'BAG NOT READABLE: {self.path}: {e}')
            return None
        counts = {m.topic_metadata.name: m.message_count for m in info.topics_with_message_count}
        dur = info.duration.nanoseconds * 1e-9 if hasattr(info.duration, 'nanoseconds') else info.duration.total_seconds()
        self.log(f'bag closed and readable: {self.path} ({dur:.1f} s)')
        for t in self.topics:
            self.log(f'  {counts[t]:7d}  {t}' if t in counts else f'   absent  {t}')
        return counts
