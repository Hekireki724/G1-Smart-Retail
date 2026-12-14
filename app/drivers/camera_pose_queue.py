"""A latest-wins mailbox for the Gazebo observer's blocking set-pose service."""
import math
import threading


def normalize_pose(data):
    az,el,radius=map(float,(data['az'],data['el'],data['radius']))
    target=list(map(float,data['target']))
    if len(target)!=3 or not all(math.isfinite(x) for x in [az,el,radius,*target]):
        raise ValueError('finite three-dimensional camera pose required')
    if any(abs(x)>100 for x in target):
        raise ValueError('camera target outside scene')
    return dict(az=az,el=max(.12,min(1.56,el)),radius=max(2.,min(35.,radius)),target=target)


class PoseMailbox:
    def __init__(self):
        self.condition=threading.Condition()
        self.requested=self.applying=self.applied=self.failed=0
        self.pending=None
        self.requested_pose=self.applied_pose=None
        self.barrier=0
        self.attempt=0
        self.state='idle'
        self.error=''

    def submit(self,raw):
        view=normalize_pose(raw)
        with self.condition:
            self.requested+=1
            self.pending=(self.requested,view)
            self.requested_pose=view
            self.state='queued';self.attempt=0;self.error=''
            self.condition.notify_all()
            return dict(queued=True,seq=self.requested)

    def apply_one(self,set_pose,frame_sequence):
        with self.condition:
            self.condition.wait_for(lambda:self.pending is not None)
            seq,view=self.pending
            self.pending=None
            self.applying=seq
        for attempt in range(1,4):
            with self.condition:
                if self.requested!=seq:
                    self.applying=0
                    return
                self.state='applying';self.attempt=attempt
            try:
                set_pose(view)
            except Exception as exc:
                with self.condition:
                    if self.requested!=seq:
                        self.applying=0
                        return
                    if attempt==3:
                        self.failed=seq;self.applying=0;self.state='failed';self.error=str(exc)
                        return
                    self.condition.wait_for(lambda:self.requested!=seq,timeout=.12*attempt)
            else:
                barrier=frame_sequence()
                with self.condition:
                    self.applied=seq;self.applying=0;self.applied_pose=view;self.barrier=barrier
                    if self.requested==seq:self.state='applied'
                return

    def status(self,frame_sequence):
        with self.condition:
            return dict(requested_seq=self.requested,applying_seq=self.applying,applied_seq=self.applied,
                        failed_seq=self.failed,state=self.state,attempt=self.attempt,error=self.error,
                        requested_pose=self.requested_pose,applied_pose=self.applied_pose,
                        after_frame_seq=self.barrier,frame_seq=frame_sequence,
                        ready=bool(self.applied and self.applied==self.requested
                                   and frame_sequence>=self.barrier+2))
