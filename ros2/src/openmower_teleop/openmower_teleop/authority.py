"""A manual source acquires authority only after its own fresh neutral observation."""

from dataclasses import dataclass, field

from .profiles import AUTO, SAMPLE


STOP = (0.0, 0.0)


@dataclass
class InputState:
    identity: object
    stamp: int
    received: float
    neutral: bool = False
    commands: frozenset = field(default_factory=frozenset)


class Authority:
    def __init__(self, expiry, output, command, mark_released):
        self.expiry = expiry
        self.output = output
        self.command = command
        self.mark_released = mark_released
        self.epoch = None
        self.owner = None
        self.inputs = {}

    def enable(self, epoch):
        if self.epoch != epoch:
            self.release()
            self.epoch = epoch

    def release(self):
        self.mark_released()
        if self.owner is not None:
            self.output(*STOP)
        self.owner = None
        self.inputs.clear()

    def lose_input(self, channel, identity=None):
        state = self.inputs.get(channel)
        if not state or (identity is not None and state.identity != identity):
            return
        if self.owner == channel:
            self.release()
        else:
            self.inputs.pop(channel, None)

    def tick(self, now):
        for channel, state in tuple(self.inputs.items()):
            if now - state.received >= self.expiry:
                self.lose_input(channel)

    def observe(self, channel, identity, stamp, now):
        self.tick(now)
        if self.epoch is None or (self.owner is not None and self.owner != channel):
            return None
        state = self.inputs.get(channel)
        if state is not None and state.identity == identity:
            if stamp <= state.stamp:
                return None
            state.stamp = stamp
            state.received = now
            return state
        if self.owner == channel:
            return None
        state = self.inputs[channel] = InputState(identity, stamp, now)
        return state

    def claim(self, channel, state):
        self.owner = channel
        self.inputs = {channel: state}

    def remote(self, identity, stamp, now, linear, angular):
        state = self.observe('remote', identity, stamp, now)
        if state is None:
            return
        if (linear, angular) == STOP:
            if self.owner == 'remote':
                self.release()
                self.inputs['remote'] = state
            else:
                self.output(*STOP)
            state.neutral = True
        elif state.neutral:
            self.claim('remote', state)
            self.output(linear, angular)

    def joy(self, identity, stamp, now, packet, output):
        state = self.observe('joy', identity, stamp, now)
        if state is None:
            return
        rising = packet.commands - state.commands
        # When RB is held, changing LB changes which chord is reported. It
        # must still take a fresh RB edge to sample or change collection mode.
        if state.commands.intersection((AUTO, SAMPLE)):
            rising -= {AUTO, SAMPLE}
        state.commands = packet.commands
        recording_armed = state.neutral
        if self.owner == 'joy' and not packet.deadman:
            self.release()
            self.inputs['joy'] = state
            state.neutral = packet.neutral
        elif self.owner == 'joy':
            output(packet.linear, packet.angular)
        elif packet.neutral:
            state.neutral = True
        elif packet.deadman:
            if state.neutral and packet.centered and not packet.commands:
                self.claim('joy', state)
                self.output(*STOP)
            else:
                state.neutral = False
        if recording_armed and len(rising) == 1:
            self.command(*next(iter(rising)))
