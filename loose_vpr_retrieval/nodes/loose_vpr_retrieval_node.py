#!/usr/bin/env python3
"""Start the loose VPR DINO/VLAD retrieval node."""

from __future__ import absolute_import

import os

import rospy

from vpr_loose_retrieval.node import LooseVprRetrieval


def main():
    levels = {"DEBUG": rospy.DEBUG, "INFO": rospy.INFO, "WARN": rospy.WARN,
              "ERROR": rospy.ERROR, "FATAL": rospy.FATAL}
    rospy.init_node("loose_vpr_retrieval", anonymous=False,
                    log_level=levels.get(os.getenv("FAVILOC_VERBOSITY"), rospy.INFO))
    try:
        LooseVprRetrieval()
        rospy.spin()
    except Exception as error:
        rospy.logfatal("Loose VPR retrieval startup failed: %s", error)
        raise


if __name__ == "__main__":
    main()
