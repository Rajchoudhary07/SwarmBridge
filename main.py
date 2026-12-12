import numpy as np
import matplotlib.pyplot as plt


# ---------------------------------
# Simulation settings
# ---------------------------------
MAP_WIDTH = 100
MAP_HEIGHT = 100

NUMBER_OF_ROBOTS = 5
COMMUNICATION_RANGE = 25
STEP_SIZE = 1.0
TIME_STEPS = 300

BASE_STATION = np.array([10.0, 10.0])


# ---------------------------------
# Initial robot positions
# ---------------------------------
robots = np.array([
    [10.0, 10.0],
    [15.0, 15.0],
    [20.0, 10.0],
    [10.0, 20.0],
    [20.0, 20.0],
], dtype=float)


# ---------------------------------
# Obstacles
# ---------------------------------
obstacles = [
    (35, 20, 15, 50),
    (65, 30, 15, 50),
    (35, 75, 45, 10),
]


def distance(point_a, point_b):
    """Return Euclidean distance between two points."""
    return np.linalg.norm(point_a - point_b)


def is_inside_obstacle(position):
    """Return True if a position is inside an obstacle."""
    x, y = position

    for obstacle_x, obstacle_y, width, height in obstacles:
        inside_x = obstacle_x <= x <= obstacle_x + width
        inside_y = obstacle_y <= y <= obstacle_y + height

        if inside_x and inside_y:
            return True

    return False


def move_towards(current_position, target_position, step_size=STEP_SIZE):
    """Move a robot a small distance toward a target."""
    direction = target_position - current_position
    length = np.linalg.norm(direction)

    if length == 0:
        return current_position.copy()

    direction = direction / length
    return current_position + direction * step_size


def build_communication_graph(robot_positions):
    """
    Build a communication graph.

    Two robots are connected if they are within communication range.
    The base station is treated as an additional node.
    """
    total_nodes = NUMBER_OF_ROBOTS + 1
    graph = np.zeros((total_nodes, total_nodes), dtype=int)

    all_positions = np.vstack([BASE_STATION, robot_positions])

    for i in range(total_nodes):
        for j in range(i + 1, total_nodes):
            if distance(all_positions[i], all_positions[j]) <= COMMUNICATION_RANGE:
                graph[i][j] = 1
                graph[j][i] = 1

    return graph


def connected_to_base(graph):
    """
    Find all nodes that have a communication path to the base station.

    Node 0 represents the base station.
    Robot i is represented by node i + 1.
    """
    connected = {0}
    queue = [0]

    while queue:
        current_node = queue.pop(0)

        for neighbor in range(len(graph)):
            if graph[current_node][neighbor] == 1:
                if neighbor not in connected:
                    connected.add(neighbor)
                    queue.append(neighbor)

    robot_connection_status = []

    for robot_index in range(NUMBER_OF_ROBOTS):
        node_index = robot_index + 1
        robot_connection_status.append(node_index in connected)

    return robot_connection_status


def choose_target(robot_index):
    """
    Generate a random exploration target.

    This is still a simple strategy; intelligent exploration
    will be added in a later version.
    """
    return np.random.uniform(
        low=[0.0, 0.0],
        high=[MAP_WIDTH, MAP_HEIGHT],
    )


def safe_move(robot_index, target):
    """
    Attempt to move a robot toward its target.

    The movement is accepted only if:
    1. The new position is inside the map.
    2. The new position is not inside an obstacle.
    3. The robot remains connected to the base.
    """
    current_position = robots[robot_index]

    proposed_position = move_towards(
        current_position,
        target,
        STEP_SIZE,
    )

    x, y = proposed_position

    # Keep the robot inside the map.
    if not (0 <= x <= MAP_WIDTH and 0 <= y <= MAP_HEIGHT):
        return

    # Reject movement into obstacles.
    if is_inside_obstacle(proposed_position):
        return

    # Temporarily test the proposed movement.
    original_position = robots[robot_index].copy()
    robots[robot_index] = proposed_position

    graph = build_communication_graph(robots)
    connection_status = connected_to_base(graph)

    # Accept movement only if the robot remains connected.
    if not connection_status[robot_index]:
        robots[robot_index] = original_position


def draw_map(robot_positions, step, connection_status):
    """Draw the simulation state."""
    plt.clf()

    # Draw obstacles.
    for obstacle_x, obstacle_y, width, height in obstacles:
        rectangle = plt.Rectangle(
            (obstacle_x, obstacle_y),
            width,
            height,
            alpha=0.35,
        )
        plt.gca().add_patch(rectangle)

    # Draw communication links between robots.
    for i in range(NUMBER_OF_ROBOTS):
        for j in range(i + 1, NUMBER_OF_ROBOTS):
            if distance(robot_positions[i], robot_positions[j]) <= COMMUNICATION_RANGE:
                plt.plot(
                    [robot_positions[i][0], robot_positions[j][0]],
                    [robot_positions[i][1], robot_positions[j][1]],
                    linestyle="--",
                    alpha=0.5,
                )

    # Draw links from the base station to robots.
    for robot_position in robot_positions:
        if distance(BASE_STATION, robot_position) <= COMMUNICATION_RANGE:
            plt.plot(
                [BASE_STATION[0], robot_position[0]],
                [BASE_STATION[1], robot_position[1]],
                linestyle=":",
                alpha=0.5,
            )

    # Draw robots.
    plt.scatter(
        robot_positions[:, 0],
        robot_positions[:, 1],
        s=100,
        label="Robots",
    )

    # Label robots and connection status.
    for index, position in enumerate(robot_positions):
        status = "Connected" if connection_status[index] else "Disconnected"

        plt.text(
            position[0] + 1,
            position[1] + 1,
            f"R{index + 1}: {status}",
            fontsize=8,
        )

    # Draw the base station.
    plt.scatter(
        [BASE_STATION[0]],
        [BASE_STATION[1]],
        marker="*",
        s=250,
        label="Base station",
    )

    plt.xlim(0, MAP_WIDTH)
    plt.ylim(0, MAP_HEIGHT)
    plt.xlabel("X position")
    plt.ylabel("Y position")
    plt.title(f"SwarmBridge — Step {step}")
    plt.grid(True)
    plt.legend(loc="upper right")
    plt.pause(0.05)


# ---------------------------------
# Main simulation loop
# ---------------------------------
plt.ion()

for step in range(TIME_STEPS):
    for robot_index in range(NUMBER_OF_ROBOTS):
        target = choose_target(robot_index)
        safe_move(robot_index, target)

    graph = build_communication_graph(robots)
    connection_status = connected_to_base(graph)

    draw_map(
        robots,
        step,
        connection_status,
    )

plt.ioff()
plt.show()