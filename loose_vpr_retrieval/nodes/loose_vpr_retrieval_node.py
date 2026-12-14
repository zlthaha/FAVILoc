#!/usr/bin/env python3
"""Start the loose VPR DINO/VLAD retrieval node."""

from __future__ import absolute_import

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger

from vpr_loose_retrieval.node import LooseVprRetrieval


def main():
    rclpy.init()
    node = None
    try:
        node = LooseVprRetrieval()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        get_logger("loose_vpr_retrieval").fatal(
            "Loose VPR retrieval startup failed: {}".format(error)
        )
        raise
    finally:
        if node is not None:
            node._shutdown()
        rclpy.try_shutdown()
        if node is not None:
            node.destroy_node()


if __name__ == "__main__":
    main()
