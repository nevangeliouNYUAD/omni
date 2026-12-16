import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
import time

def send_goal():
    rclpy.init()

    # Create a node and an action client
    node = rclpy.create_node('planner_action_client')
    action_client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')

    # Wait for the action server to be available
    print("Waiting for action server...")
    action_client.wait_for_server(3.0)

    print("Action server is ready. Sending goal...")

    # Create the goal message
    goal_msg = ComputePathToPose.Goal()

    # Set start pose (e.g., robot's current pose)
    goal_msg.start = PoseStamped()
    goal_msg.start.header.frame_id = 'map'
    goal_msg.start.pose.position.x = 0.0
    goal_msg.start.pose.position.y = 0.0
    goal_msg.start.pose.orientation.w = 1.0  # No rotation

    # Set goal pose (e.g., target pose)
    goal_msg.goal = PoseStamped()
    goal_msg.goal.header.frame_id = 'map'
    goal_msg.goal.pose.position.x = 0.5
    goal_msg.goal.pose.position.y = 0.0
    goal_msg.goal.pose.orientation.w = 1.0  # No rotation

    # Send the goal asynchronously
    future = action_client.send_goal_async(goal_msg)
     # Wait for the result asynchronously
    print("Waiting for result...")
    rclpy.spin_until_future_complete(node, future)

    # Now that the future is complete, check the result
    goal_handle = future.result()
    
     # Debugging the goal handle status
    if goal_handle:
        print("Goal handle status:", goal_handle.status)
    else:
        print("No goal handle returned. The goal might have been rejected or an error occurred.")

    
    # Check if the goal was accepted
    if goal_handle and goal_handle.accepted:
        print("Goal was accepted, waiting for result...")
        
        # Now, we'll check the goal status periodically while it's executing
        while goal_handle.status == 2:  # Status 2 is 'executing'
            print("Goal is still executing... waiting for completion.")
            time.sleep(1.0)  # Sleep for a short while before checking again

        # After the goal completes, retrieve the result
        if goal_handle.status == 3:  # Status 3 is 'succeeded'
            print("Goal execution succeeded. Retrieving result...")
            result = goal_handle.get_result()
            if result:
                print('Received path:', result.path)
            else:
                print('No result received or there was an error in the result.')
        else:
            print(f"Goal failed with status: {goal_handle.status}")

    else:
        print('Goal was rejected by the server or failed.')

    rclpy.shutdown()

if __name__ == '__main__':
    send_goal()

