#!/usr/bin/env python3
import click
import rclpy
from rclpy.executors import MultiThreadedExecutor
from minder1_policy_learning.robot_interface import RobotInterface
from agents.model_tester import ModelInterface

# Robot interface will load the arm_id and the config from the same path as the model_interface
@click.command()
@click.option("-i", "--model_id", type=str, default="", help="The id of the model to use.")
@click.option("-e", "--epoch", type=int, default=-1, help="The epoch of the model to use.")
def main(model_id, epoch):
    rclpy.init(args=None)
    # If num_threads is not given, all threads the cpu can provide will be used
    executor = MultiThreadedExecutor()
    model_interface = ModelInterface(model_id, epoch)
    robot_interface = RobotInterface(model_interface)
    executor.add_node(robot_interface)
    executor.spin()
    robot_interface.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
