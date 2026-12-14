"""One-shot timers which release the node's reference before dispatching work."""


def call_later(node, delay_s, callback):
    # Arm only after assigning the handle: another executor thread can otherwise
    # invoke a short timer before create_timer returns.
    def fire():
        node.destroy_timer(timer)
        callback()

    timer = node.create_timer(delay_s, fire, autostart=False)
    timer.reset()
    return timer
