from snake_localization.chassis import ChassisNode, run, transform


class VirtualChassis(ChassisNode):
    def __init__(self):
        super().__init__('virtual_chassis')
        self.create_timer(0.02, self.update)

    def update(self):
        if result := self.estimate('world'):
            center, rotation, _ = result
            stamp = self.get_clock().now().to_msg()
            self.broadcaster.sendTransform(transform(stamp, 'world', 'virtual_chassis', rotation, center))
            self.publish_rpy(rotation)


def main():
    run(VirtualChassis)
