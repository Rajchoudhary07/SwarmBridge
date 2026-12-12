import numpy as np
import matplotlib.pyplot as plt


# -----------------------------
# Simulation settings
# -----------------------------
MAP_WIDTH = 100
MAP_HEIGHT = 100
NUMBER_OF_ROBOTS = 5
COMMUNICATION_RANGE = 25
TIME_STEPS = 200


# -----------------------------
# Create robot positions
# -----------------------------
robots = np.array([
    [10.0, 10.0],
    [15.0, 15.0],
    [20.0, 10.0],
    [10.0, 20.0],
    [20.0, 20.0],
])


# -----------------------------
# Create obstacles
# -----------------------------
obstacles = [
    (35, 20, 15, 50),
    (65, 30, 15, 50),
    (35, 75, 45, 10),
]


def distance(point_a, point_b):
    """Calculate Euclidean distance between two points."""
    return np.linalg.norm(point_a - point_b)


def move_robot_towards(robot_position, target_position, step_size=1.0):
    """Move a robot a small step toward a target."""
    direction = target_position - robot_position
    length = np.linalg.norm(direction)

    if length == 0:
        return robot_position

    direction = direction / length
    return robot_position + direction * step_size


def is_inside_obstacle(position):
    """Check whether a position is inside any rectangular obstacle."""
    x, y = position

    for obstacle_x, obstacle_y, width, height in obstacles:
        if (
            obstacle_x <= x <= obstacle_x + width
            and obstacle_y <= y <= obstacle_y + height
        ):
            return True

    return False


def draw_map(robot_positions, step):
    """Draw the current simulation state."""
    plt.clf()

    # Draw obstacles
    for obstacle_x, obstacle_y, width, height in obstacles:
        rectangle = plt.Rectangle(
            (obstacle_x, obstacle_y),
            width,
            height,
            fill=True,
            alpha=0.35,
        )
        plt.gca().add_patch(rectangle)

    # Draw communication links
    for i in range(NUMBER_OF_ROBOTS):
        for j in range(i + 1, NUMBER_OF_ROBOTS):
            if distance(robot_positions[i], robot_positions[j]) <= COMMUNICATION_RANGE:
                plt.plot(
                    [robot_positions[i][0], robot_positions[j][0]],
                    [robot_positions[i][1], robot_positions[j][1]],
                    linestyle="--",
                    alpha=0.5,
                )

    # Draw robots
    plt.scatter(
        robot_positions[:, 0],
        robot_positions[:, 1],
        s=100,
        label="Robots",
    )

    # Label robots
    for index, position in enumerate(robot_positions):
        plt.text(
            position[0] + 1,
            position[1] + 1,
            f"R{index + 1}",
        )

    # Draw base station
    plt.scatter(
        [10],
        [10],
        marker="*",
        s=250,
        label="Base station",
    )

    plt.xlim(0, MAP_WIDTH)
    plt.ylim(0, MAP_HEIGHT)
    plt.xlabel("X position")
    plt.ylabel("Y position")
    plt.title(f"SwarmBridge — Simulation step {step}")
    plt.grid(True)
    plt.legend()
    plt.pause(0.05)


# -----------------------------
# Main simulation loop
# -----------------------------
plt.ion()

for step in range(TIME_STEPS):
    for robot_index in range(NUMBER_OF_ROBOTS):
        current_position = robots[robot_index]

        # Each robot explores toward a random target
        target = np.random.uniform(
            low=[0, 0],
            high=[MAP_WIDTH, MAP_HEIGHT],
        )

        new_position = move_robot_towards(
            current_position,
            target,
            step_size=1.0,
        )

        # Keep robots out of obstacles
        if not is_inside_obstacle(new_position):
            robots[robot_index] = new_position

    draw_map(robots, step)

plt.ioff()
plt.show()