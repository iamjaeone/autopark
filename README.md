# Autonomous parking on an RC car

An RC car that drives along a wall, finds an empty space, and parks in it. Runs on the Infineon AURIX TC375 Lite Kit.

<img src="resources/autopark.gif" width="400" alt="The car drives along a wall, finds a space, turns, and backs into it">

Built in July and August 2025 as part of a team project at Hyundai AutoEver Embedded SW School. Two of the six team members worked on parking, and I was one of them.

## How it parks

1. **Find a space:** the car follows the wall on its left. When the left distance stays large for 30 readings in a row, it has found a space and stops.
2. **Turn:** it turns 90 degrees.
3. **Back in:** it reverses into the space.

The turn and the reverse run for a set time. They do not use the sensors.

## Following the wall

<img src="resources/wall_following.gif" width="400" alt="The car keeps parallel to a wall as it drives">

One ultrasonic sensor on the left keeps the car parallel to the wall. It gives a distance, not an angle, and the readings are noisy.

- A moving average of six readings smooths the distance.
- The change in distance shows whether the car is turning toward the wall or away from it.
- That change sets the speed difference between the left and right motors.
- After five small corrections in a row, the car drives straight until it finds a space.

The sensor stops giving usable readings when the car is more than about 15 degrees off the wall.

## Tuning

The car takes commands over Bluetooth: `p` parks, and `t` opens a menu to change speed, gains, and timing without flashing again.

## Code

| Path | Contents |
| --- | --- |
| `src/ASW/autopark` | Parking steps and wall following |
| `src/BSW/Service` | Motor, ultrasonic sensor, Bluetooth |
| `src/BSW/MCAL` | PWM, UART, and port drivers |
| `src/Libraries` | Infineon iLLD |

Control code (`ASW`) and hardware code (`BSW`) are separate, so each part of the team could use the same drivers.
