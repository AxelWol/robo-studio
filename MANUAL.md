# Braccio Studio manual

This manual explains the app, every command, and how to build your own programs. Everything works in simulation, so you can follow it without an arm.

All examples are in the app under **File > Demos**.

1. [The window](#1-the-window)
2. [Your first program](#2-your-first-program)
3. [Points and positions](#3-points-and-positions)
4. [Working with blocks](#4-working-with-blocks)
5. [Commands](#5-commands)
6. [Values, variables and conditions](#6-values-variables-and-conditions)
7. [Larger examples](#7-larger-examples)
8. [Checking and running](#8-checking-and-running)
9. [The cell: parts, obstacles, bases and tools](#9-the-cell-parts-obstacles-bases-and-tools)
10. [Setup](#10-setup)
11. [Using the real arm](#11-using-the-real-arm)
12. [Files, undo and keys](#12-files-undo-and-keys)
13. [Messages and what to do](#13-messages-and-what-to-do)

## 1. The window

![The app while it stacks four boxes](docs/images/overview.png)

| Area | What it is for |
|---|---|
| Top bar | File menu, undo, running programs, speed, state, **STOP** |
| Left | **Program** (blocks), **Points**, **Cell** (objects around the arm), **Setup** |
| Middle | 3D view. The yellow line is the path of the fingertips |
| Right | Connection to the real arm, arm speed, jogging, settings of the selected block |
| Bottom | Charts, signals and variables, log, program listing |

In the 3D view, drag to turn, right-drag to move and use the wheel to zoom. **3D**, **Front**, **Side** and **Top** are fixed views.

The word next to **STOP** shows what moves: **SIMULATION** is only the picture, **LIVE ARM** is the real arm too.

## 2. Your first program

This program moves the arm between two points.

1. Choose **File > New project**. It has one empty program, `Main`, and one point, `HOME`, with the arm upright. **New project** keeps your [calibration](#calibrate-the-servos) and resets the other values under **Setup**.
2. On the right under **Jog**, hold **+** and **−** to move the joints to about Base 120°, Shoulder 100°, Elbow 130°, Wrist pitch 130°.
3. Press **Teach point**. The pose is saved as `P1`.
4. Move only the base, to about 60°, and press **Teach point** again. This is `P2`.
5. Open the **Program** tab and click **PTP** four times. Each click adds a block that moves to `HOME`.
6. Click the second block. On the right under **Block**, set **Target** to `P1`. Set the third block to `P2`. The first and last stay at `HOME`.
7. Press **Check**. The app tries the program at once and reports the time it takes, or the block with a problem.
8. Press **Run**.
9. Choose **File > Save project**.

Now try this: delete the third block, click the second one, then click **LIN** and set its target to `P2`. Run it again. The fingertips now travel in a straight line instead of a curve.

## 3. Points and positions

A **point** is a saved pose of the arm. It stores the joint angles.

| Value | Meaning |
|---|---|
| X | Forward from the centre of the base, in mm |
| Y | To the side, in mm |
| Z | Height above the table, in mm |
| Tilt | Direction of the gripper: 0° up, 90° level, 180° straight down |
| Roll | Turn of the gripper about its own axis |

The arm has five joints and a gripper. It cannot point the gripper in any direction at any place: the gripper always lies in the plane that runs through the base axis. Close to the table, it works best 230 to 300 mm from the base, with a tilt between 130° and 150°.

**Teaching.** Jog the arm to a pose, then press **Teach point**.

- **Joints** moves one joint at a time.
- **Cartesian** moves the fingertips along X, Y or Z, or changes tilt and roll.
- The slider sets the jogging speed. **T1 slow** makes it slower still.

**The Points tab** lists all points.

| Control | What it does |
|---|---|
| Name field | Renames the point. Blocks that use it follow |
| **Go** | Moves there at 50 % speed, gripper included. In live mode the real arm moves too |
| **Update** | Overwrites the point with the current pose |
| **Delete** | Removes the point. Blocks that use it then fail |
| **Edit** | Type exact joint angles (A1 to A6) or X, Y, Z and tilt |

A position typed under **Edit** that the arm cannot reach is ignored.

**Offsets.** Each target has three offset fields. `CORNER` with offset X 60 is the place 60 mm further along X than `CORNER`. One taught point is often enough for a whole shape, and offsets may contain [variables](#6-values-variables-and-conditions).

**The gripper is separate.** In a program, a move to a point never opens or closes the gripper. Only the gripper command does.

## 4. Working with blocks

![A selected block and its settings on the right](docs/images/block.png)

| To do this | Do that |
|---|---|
| Add a block | Click it in the palette to add it after the selected block, or drag it into place |
| Put a block inside a loop or IF | Drag it onto **drop blocks here**, or onto the lower half of the loop block |
| Move a block | Drag it. Everything inside it moves along |
| Edit a block | Click it. Its settings appear on the right under **Block** |
| Copy or delete a block | **Duplicate** or **Delete** under **Block**. The Delete key works too |
| Skip a block for now | Untick **Enabled**. It turns grey |
| Stop at a block | Click the small circle on its left. A red dot is a breakpoint |

Blocks run from top to bottom. The running one has a green frame, and one that failed **Check** has a red frame. Programs can only be edited while none is loaded: press **End** first.

**Several programs.** Use the list at the top of the **Program** tab to switch, **+** for a new one, and the text field to rename. **Run**, **Step** and **Check** use the program that is shown there, not always `Main`.

## 5. Commands

| Button | Shown as | What it does |
|---|---|---|
| [PTP](#ptp-fast-move) | `PTP P1 VEL=50%` | Moves the quickest way |
| [LIN](#lin-straight-line) | `LIN P1 VEL=40 mm/s` | Moves in a straight line |
| [CIRC](#circ-arc) | `CIRC P1, P2 VEL=40 mm/s` | Moves in an arc |
| [Open, Close](#open-and-close-gripper) | `GRIPPER 15°` | Moves the gripper |
| [Wait](#wait-pause-for-a-time) | `WAIT SEC 1` | Waits for a time |
| [Wait for](#wait-for-wait-for-a-condition) | `WAIT FOR in1 == 1` | Waits until a condition is true |
| [Halt](#halt-wait-for-the-operator) | `HALT` | Pauses until you continue |
| [Set](#set-variable) | `n = 0` | Stores a value |
| [Repeat](#repeat-fixed-number-of-rounds) | `REPEAT 3 TIMES` | Repeats a fixed number of times |
| [While](#while-repeat-as-long-as-something-is-true) | `WHILE in1 == 0` | Repeats while a condition is true |
| [If](#if-and-else-decide) | `IF 1 == 1 THEN` | Chooses between two ways |
| [Call](#call-subprogram) | `Pick()` | Runs another program |
| [Base](#base-shift-the-work-area) | `BASE = WORLD` | Shifts all following targets |
| [Tool](#tool-longer-gripper) | `TOOL = GRIPPER` | Allows for a tool in the gripper |
| [Message, Comment](#message-and-comment) | `MESSAGE "Hello"`, `; Note` | Writes to the log, or notes something |

### PTP: fast move

PTP means *point to point*. All joints start and stop together, and the fingertips follow a curve. Use it for longer ways through free space.

| Setting | Meaning |
|---|---|
| Target, Offset | Where to go |
| speed % | 1 to 100 % of the arm speed |
| blend % | See [Blending](#blending-smooth-corners) |

**Teach target here** overwrites the target point with the arm's current pose. Every other block that uses this point changes too.

**Example: First moves.** Two points at different speeds, then a message in the log.

Points: `LEFT` X 280, Y 80, Z 120, tilt 130°; `RIGHT` X 280, Y -80, Z 120, tilt 130°

```text
DEF Main()
  ; Visits two points and returns
  PTP HOME VEL=100%
  PTP LEFT VEL=100%
  PTP RIGHT VEL=50%
  PTP HOME VEL=100%
  MESSAGE "Hello from the arm"
END
```

**Example: Wave hello.** Points can be any pose. These three were set joint by joint: the wrist tilts and turns.

Points: `RAISED` X 180, Y 0, Z 469, tilt 30°; `WAVE_A` X 250, Y 0, Z 399, tilt 60°; `WAVE_B` X 84, Y 0, Z 495, tilt 0°

```text
DEF Main()
  ; Waves with the wrist
  PTP HOME VEL=100%
  PTP RAISED VEL=100%
  REPEAT 3 TIMES
    PTP WAVE_A VEL=100% BLEND 50%
    PTP WAVE_B VEL=100% BLEND 50%
  ENDREPEAT
  PTP HOME VEL=100%
  MESSAGE "Hello!"
END
```

### LIN: straight line

The fingertips move in a straight line at the given speed, from 1 to 300 mm/s. If a joint cannot keep up, the move is slower. Tilt changes evenly along the way.

Use LIN close to objects: straight down to a part and straight up again. A line can fail although both ends are reachable, because the arm cannot reach a place in between. **Check** finds this. Use PTP then, or another tilt.

**Example: Straight lines.** A rectangle from a single point and three offsets.

Points: `CORNER` X 210, Y -40, Z 80, tilt 140°

```text
DEF Main()
  ; A rectangle, 60 x 80 mm
  PTP HOME VEL=100%
  PTP CORNER VEL=100%
  LIN CORNER:{X 60, Y 0, Z 0} VEL=50 mm/s
  LIN CORNER:{X 60, Y 80, Z 0} VEL=50 mm/s
  LIN CORNER:{X 0, Y 80, Z 0} VEL=50 mm/s
  LIN CORNER VEL=50 mm/s
  PTP HOME VEL=100%
END
```

### CIRC: arc

Moves in an arc from the current position through **Via** to **End**. The three places must not lie on one line. A full circle takes two arcs. The block has no **Teach target here**, so teach its points first.

**Example: Circle.** `CENTRE` is the middle, and the offsets are the radius of 40 mm.

Points: `CENTRE` X 240, Y 0, Z 100, tilt 140°

```text
DEF Main()
  ; Two half circles, radius 40 mm
  PTP HOME VEL=100%
  PTP CENTRE:{X -40, Y 0, Z 0} VEL=100%
  CIRC CENTRE:{X 0, Y 40, Z 0}, CENTRE:{X 40, Y 0, Z 0} VEL=50 mm/s
  CIRC CENTRE:{X 0, Y -40, Z 0}, CENTRE:{X -40, Y 0, Z 0} VEL=50 mm/s
  PTP HOME VEL=100%
END
```

### Blending: smooth corners

Without blending the arm stops at every target. With **blend %** above 0, the next move starts before this one ends. That saves time and rounds off the corner, so the arm does not reach the target exactly.

- 0 % stops exactly at the target, 100 % gives the smoothest corner.
- Blend moves in free space. Do not blend where you grip, place or draw a sharp corner.
- Blending needs a following move. The gripper, Wait, Wait for, Message, Halt, Tool and a breakpoint make the arm stop first.
- With blending the app works ahead: a Set or If after the move is worked out before the move ends. If the decision depends on an input, set the blend to 0 % so it is read on arrival.

**Example: Smooth corners.** The same zigzag twice. Compare the two paths in the **Top** view.

Points: `START` X 215, Y -40, Z 90, tilt 140°

```text
DEF Main()
  ; The same zigzag, first with stops, then smooth
  PTP HOME VEL=100%
  PTP START VEL=100%
  LIN START:{X 50, Y 20, Z 0} VEL=60 mm/s
  LIN START:{X 0, Y 40, Z 0} VEL=60 mm/s
  LIN START:{X 50, Y 60, Z 0} VEL=60 mm/s
  LIN START:{X 0, Y 80, Z 0} VEL=60 mm/s
  MESSAGE "Now with blending"
  PTP START VEL=100%
  LIN START:{X 50, Y 20, Z 0} VEL=60 mm/s BLEND 100%
  LIN START:{X 0, Y 40, Z 0} VEL=60 mm/s BLEND 100%
  LIN START:{X 50, Y 60, Z 0} VEL=60 mm/s BLEND 100%
  LIN START:{X 0, Y 80, Z 0} VEL=60 mm/s BLEND 100%
  PTP HOME VEL=100%
END
```

### Open and Close: gripper

Both buttons add the same command, with 15° to open and 65° to close. The range is 10° (open) to 73° (closed).

In the simulation, the gripper picks up a **part** when it closes past 55° with the fingertips on it. It lets go when it opens below 45°.

On the real arm, choose an angle that holds the object without squeezing it. A gripper that cannot reach its angle keeps pushing and strains its motor.

### Wait: pause for a time

Waits a number of seconds, for example `0.5`. The **Speed** slider does not change it.

**Example: Gripper and wait.** Opens and closes three times.

Points: `SHOW` X 280, Y 0, Z 180, tilt 112°

```text
DEF Main()
  ; Opens and closes the gripper three times
  PTP HOME VEL=100%
  PTP SHOW VEL=100%
  REPEAT 3 TIMES
    GRIPPER 15°
    WAIT SEC 0.5
    GRIPPER 65°
    WAIT SEC 0.5
  ENDREPEAT
  GRIPPER 45°
  PTP HOME VEL=100%
END
```

### Wait for: wait for a condition

Waits until a [condition](#conditions) is true. The usual use is an input signal: `in1 == 1` waits until `in1` is on.

The inputs `in1` to `in8` are switches in the app, under **Signals and variables** at the bottom. They are simulated and not connected to pins of the Arduino.

**Example: Signals.** Press **Run**, open **Signals and variables** and click `in1`. The arm moves right, or left if `in2` is on. Click `in1` again for the next round.

Points: `LEFT` X 270, Y 100, Z 120, tilt 130°; `RIGHT` X 270, Y -100, Z 120, tilt 130°

```text
DEF Main()
  ; in1 starts a move, in2 chooses the side
  PTP HOME VEL=100%
  REPEAT 3 TIMES
    MESSAGE "Waiting for in1"
    WAIT FOR in1 == 1
    IF in2 == 1 THEN
      PTP LEFT VEL=100%
    ELSE
      PTP RIGHT VEL=100%
    ENDIF
    MESSAGE "Switch in1 off again"
    WAIT FOR in1 == 0
  ENDREPEAT
  PTP HOME VEL=100%
END
```

![The signal example, with the inputs at the bottom](docs/images/signals.png)

### Halt: wait for the operator

Pauses the program. **Run** changes to **Continue**.

**Example: Stop and check.**

Points: `SHOW` X 280, Y 0, Z 160, tilt 115°

```text
DEF Main()
  ; Shows the part, then waits for you
  PTP HOME VEL=100%
  PTP SHOW VEL=100%
  MESSAGE "Look at the part, then press Continue"
  HALT
  PTP HOME VEL=100%
END
```

### Set: variable

Stores a value under a name: **Variable** `n`, **Value** `n + 1`. See [Values, variables and conditions](#6-values-variables-and-conditions).

### Repeat: fixed number of rounds

Runs the blocks inside a number of times. **Times** may be a number, a variable or a calculation. It is worked out once, before the first round. With 0, the blocks are skipped.

**Example: Rows and columns.** A loop inside a loop visits nine places, and the variables turn into offsets.

Points: `GRID` X 260, Y -40, Z 50, tilt 140°

```text
DEF Main()
  ; Dips into a grid of 3 x 3 positions
  PTP HOME VEL=100%
  row = 0
  REPEAT 3 TIMES
    col = 0
    REPEAT 3 TIMES
      PTP GRID:{X row * 25, Y col * 40, Z 25} VEL=100%
      LIN GRID:{X row * 25, Y col * 40, Z 0} VEL=60 mm/s
      LIN GRID:{X row * 25, Y col * 40, Z 25} VEL=80 mm/s
      col = col + 1
    ENDREPEAT
    row = row + 1
  ENDREPEAT
  PTP HOME VEL=100%
END
```

### While: repeat as long as something is true

Checks the condition before every round. If it is false at the start, nothing runs. Change something inside the loop that ends it, or it runs until you press **End**.

**Example: Growing square.** The variable `size` is used in the offsets, so each square is larger.

Points: `CORNER` X 205, Y -40, Z 90, tilt 140°

```text
DEF Main()
  ; Squares of 20, 40, 60 and 80 mm
  PTP HOME VEL=100%
  PTP CORNER VEL=100%
  size = 20
  WHILE size <= 80
    LIN CORNER:{X size, Y 0, Z 0} VEL=60 mm/s
    LIN CORNER:{X size, Y size, Z 0} VEL=60 mm/s
    LIN CORNER:{X 0, Y size, Z 0} VEL=60 mm/s
    LIN CORNER VEL=60 mm/s
    size = size + 20
  ENDWHILE
  PTP HOME VEL=100%
END
```

### If and Else: decide

Runs the upper blocks if the condition is true, and the blocks under **ELSE** if not. Either part may stay empty.

**Example: Patrol.** Conditions joined with `and`, `or` and `not`.

Points: `LEFT` X 260, Y 120, Z 150, tilt 125°; `RIGHT` X 260, Y -120, Z 150, tilt 125°

```text
DEF Main()
  ; Patrols, nods in rounds 2 and 4, ends after round 4
  PTP HOME VEL=100%
  round = 1
  done = false
  WHILE not done and round < 100
    PTP LEFT VEL=100%
    PTP RIGHT VEL=100%
    IF round == 2 or round == 4 THEN
      LIN RIGHT:{X 0, Y 0, Z -40} VEL=80 mm/s
      LIN RIGHT VEL=80 mm/s
    ENDIF
    done = round >= 4
    round = round + 1
  ENDWHILE
  PTP HOME VEL=100%
END
```

**Example: Left or right.** Four cubes go to the left and right in turn. `n % 2` is the remainder after dividing by 2, so it is 0 for every second cube. `(n - n % 2) / 2 * 50` moves the place on by 50 mm after each pair.

Points: `PICK` X 240, Y -90, Z 20, tilt 150°; `LEFT` X 30, Y 245, Z 21, tilt 150°; `RIGHT` X 30, Y -245, Z 21, tilt 150°

```text
DEF Main()
  ; Sorts four cubes by turns to the left and right
  PTP HOME VEL=100%
  n = 0
  REPEAT 4 TIMES
    GRIPPER 15°
    PTP PICK:{X 0, Y n * 60, Z 45} VEL=100%
    LIN PICK:{X 0, Y n * 60, Z 0} VEL=40 mm/s
    GRIPPER 65°
    LIN PICK:{X 0, Y n * 60, Z 45} VEL=60 mm/s
    IF n % 2 == 0 THEN
      PTP LEFT:{X (n - n % 2) / 2 * 50, Y 0, Z 45} VEL=100%
      LIN LEFT:{X (n - n % 2) / 2 * 50, Y 0, Z 0} VEL=40 mm/s
      GRIPPER 15°
      LIN LEFT:{X (n - n % 2) / 2 * 50, Y 0, Z 45} VEL=60 mm/s
    ELSE
      PTP RIGHT:{X (n - n % 2) / 2 * 50, Y 0, Z 45} VEL=100%
      LIN RIGHT:{X (n - n % 2) / 2 * 50, Y 0, Z 0} VEL=40 mm/s
      GRIPPER 15°
      LIN RIGHT:{X (n - n % 2) / 2 * 50, Y 0, Z 45} VEL=60 mm/s
    ENDIF
    n = n + 1
  ENDREPEAT
  PTP HOME VEL=100%
END
```

### Call: subprogram

Runs another program of the project and then goes on. Use it for steps you need several times, or to keep `Main` short.

- Create the program with **+** first, then add **Call** and choose it.
- **Call** starts with `Main` selected. Choose another program, or `Main` calls itself until the app stops it.
- Variables, base and tool are shared. What a subprogram changes stays changed.
- Up to 32 programs can be nested.

There is an example under [Fill a tray](#fill-a-tray).

### Base: shift the work area

A base moves and turns all following targets. Program a task once, then run it at several places.

Create bases in the **Cell** tab: X, Y and Z in mm, and **rot** for a turn about the robot's vertical axis. Targets are turned first, then moved.

**World** switches the shift off. Do this before you move to `HOME`: a base shifts `HOME` too, and the arm usually cannot reach that. A program always starts without a base.

**Example: Three bases.** `LEFT` is turned by 50°, `RIGHT` by −50°, and both are 20 mm higher.

Points: `CORNER` X 215, Y -25, Z 80, tilt 140°

```text
DEF Main()
  ; One square, drawn at three places
  PTP HOME VEL=100%
  Square()
  BASE = LEFT
  Square()
  BASE = RIGHT
  Square()
  BASE = WORLD
  PTP HOME VEL=100%
END

DEF Square()
  PTP CORNER VEL=100%
  LIN CORNER:{X 50, Y 0, Z 0} VEL=60 mm/s
  LIN CORNER:{X 50, Y 50, Z 0} VEL=60 mm/s
  LIN CORNER:{X 0, Y 50, Z 0} VEL=60 mm/s
  LIN CORNER VEL=60 mm/s
END
```

![One square, drawn at three places](docs/images/bases.png)

### Tool: longer gripper

Tells the app that something sticks out of the gripper, such as a pen. Create tools in the **Cell** tab with their **extra length**, from −60 to 200 mm.

With a tool selected, lines, arcs, speeds and the table check apply to its tip. Points keep their joint angles, so the arm takes the same pose as before and the tool reaches further. **Gripper** switches the tool off.

**Example: Draw a house.** The pen is 60 mm long. `PAPER` was taught with the empty gripper 67 mm above the table, so the tip of the pen is 20 mm above it.

Points: `PAPER` X 235, Y -25, Z 67, tilt 142°

```text
DEF Main()
  ; Draws a house in one line with a 60 mm pen
  PTP HOME VEL=100%
  TOOL = PEN
  PTP PAPER:{X 0, Y 0, Z 20} VEL=100%
  LIN PAPER VEL=40 mm/s
  LIN PAPER:{X 35, Y 0, Z 0} VEL=40 mm/s
  LIN PAPER:{X 35, Y 50, Z 0} VEL=40 mm/s
  LIN PAPER:{X 0, Y 50, Z 0} VEL=40 mm/s
  LIN PAPER VEL=40 mm/s
  LIN PAPER:{X 35, Y 50, Z 0} VEL=40 mm/s
  LIN PAPER:{X 55, Y 25, Z 0} VEL=40 mm/s
  LIN PAPER:{X 35, Y 0, Z 0} VEL=40 mm/s
  LIN PAPER:{X 0, Y 50, Z 0} VEL=40 mm/s
  LIN PAPER:{X 0, Y 50, Z 20} VEL=60 mm/s
  TOOL = GRIPPER
  PTP HOME VEL=100%
END
```

![The house, drawn in one line](docs/images/house.png)

To really draw, the pen has to touch the paper:

1. Put the paper on a flat board about 10 mm high. The arm cannot draw this house lower than that. Do not add the board as an obstacle, or the app stops the pen before it touches.
2. In **Setup**, set **Fingertip clearance to table** to 5 mm. This only allows lower positions, it does not lower the drawing.
3. In the **Points** tab, open **Edit** for `PAPER` and lower Z in small steps, from 67 to about 57 mm. Use a soft pen, and press **Check** after each change.

### Message and Comment

**Message** writes a text to the **Log** and to the line at the bottom right. It cannot show variables. Look at those under **Signals and variables**.

**Comment** does nothing. It is a note for the reader.

## 6. Values, variables and conditions

Offsets, times, counts, values and conditions can all be calculated.

| Kind | Signs | Example |
|---|---|---|
| Calculate | `+` `-` `*` `/` `%` (remainder) | `n * 60 + 10` |
| Compare | `==` `!=` `<` `<=` `>` `>=` | `n < 4` |
| Combine | `and` `or` `not` | `in1 and not in2` |
| Group | `( )` | `(n + 1) * 30` |
| Truth values | `true` is 1, `false` is 0 | `done == true` |

- Write decimals with a point: `0.5`, not `0,5`.
- `*`, `/` and `%` come before `+` and `-`, then comparisons, then `and`, then `or`. `not` applies only to what directly follows it: write `not (n == 3)`.
- `=` in a condition means the same as `==`.

### Variables

- Names consist of letters, digits and `_`, and do not start with a digit. `n` and `N` are different.
- **Set** creates a variable if it does not exist yet. Using one before it has a value is an error.
- **+ Variable** under **Signals and variables** adds one with a start value, named `v1`, `v2` and so on. For a name of your own, use **Set** at the start of the program.
- Every run starts again with the start values. The inputs `in1` to `in8` keep their state.

### Conditions

A condition is true if its result is not 0.

| Condition | True when |
|---|---|
| `in1 == 1` | Input 1 is on |
| `in1` | The same, shorter |
| `n >= 3 and n <= 5` | n is 3, 4 or 5 |
| `n % 2 == 0` | n is even |
| `not done` | `done` is 0 |
| `true` | Always. `WHILE true` repeats until you press **End** |

### Useful patterns

| Goal | How |
|---|---|
| Count | `n = 0` before the loop, `n = n + 1` at its end |
| A row of places | Offset X `n * 40` |
| Rows of 3 | `col = n % 3`, `row = (n - col) / 3`, then offsets X `row * 40` and Y `col * 40` |
| Every third time | If `n % 3 == 0` |
| Wait for a button press | Wait for `in1 == 1`, then Wait for `in1 == 0` |
| Approach and leave a part | PTP with offset Z `45`, LIN with Z `0`, gripper, LIN with Z `45` |

## 7. Larger examples

### Fill a tray

Four cubes go into two rows of two. `Main` counts, `Pick` and `Place` do the work. `Place` turns the counter into a row and a column.

Points: `PICK` X 250, Y -90, Z 20, tilt 145°; `TRAY` X -25, Y 250, Z 31, tilt 145°

```text
DEF Main()
  ; Moves four cubes into 2 rows of 2
  PTP HOME VEL=100%
  n = 0
  REPEAT 4 TIMES
    Pick()
    Place()
    n = n + 1
  ENDREPEAT
  PTP HOME VEL=100%
  MESSAGE "Tray is full"
END

DEF Pick()
  GRIPPER 15°
  PTP PICK:{X 0, Y n * 60, Z 45} VEL=100%
  LIN PICK:{X 0, Y n * 60, Z 0} VEL=40 mm/s
  GRIPPER 65°
  LIN PICK:{X 0, Y n * 60, Z 45} VEL=60 mm/s
END

DEF Place()
  col = n % 2
  row = (n - col) / 2
  PTP TRAY:{X row * 50, Y col * 50, Z 35} VEL=100%
  LIN TRAY:{X row * 50, Y col * 50, Z 0} VEL=40 mm/s
  GRIPPER 15°
  LIN TRAY:{X row * 50, Y col * 50, Z 35} VEL=60 mm/s
END
```

The cubes and the tray are listed in the **Cell** tab.

![The tray example with its cubes and tray in the Cell tab](docs/images/cell.png)

### Over the wall

The straight way from `A` to `B` would hit the wall. The arm lifts first, moves across, then goes down.

Points: `A` X 280, Y -80, Z 50, tilt 135°; `B` X 280, Y 80, Z 50, tilt 135°

```text
DEF Main()
  ; Lifts the gripper over an obstacle
  PTP HOME VEL=100%
  PTP A:{X 0, Y 0, Z 70} VEL=100%
  LIN A VEL=60 mm/s
  LIN A:{X 0, Y 0, Z 70} VEL=80 mm/s BLEND 60%
  LIN B:{X 0, Y 0, Z 70} VEL=80 mm/s BLEND 60%
  LIN B VEL=60 mm/s
  LIN B:{X 0, Y 0, Z 70} VEL=80 mm/s
  PTP HOME VEL=100%
END
```

Try this: disable the two blocks with `BLEND` and press **Check**. The app reports that the gripper would hit the wall.

![The path over the wall](docs/images/wall.png)

### Demos

| Demo | What to look at |
|---|---|
| Pick and place | A loop, offsets with a variable and a subprogram |
| Stack four boxes | One subprogram per box, each with its own points |
| 20 random points | Many PTP moves. The points are new every time you open it |

![The list of demos and examples](docs/images/demos.png)

## 8. Checking and running

| Control | What it does |
|---|---|
| **Check** | Tries the program at once, without moving. Reports the time or the first problem |
| **Run** | Starts the program shown in the **Program** tab, and puts simulated parts back first |
| **Pause**, **Continue** | Brakes along the path, then goes on |
| **Step** | Runs one block, then pauses |
| **End** | Stops at once and unloads the program, so you can edit it |
| **STOP** | Stops everything and leaves live mode |
| **Speed** | Slows down moves, from 1 to 100 % |

**Check** covers reach, joint limits, the table, the arm itself and obstacles.

- It assumes that every **Wait for** comes true.
- It uses the inputs as they are now. A `WHILE in1 == 0` that waits for you never ends in a check, and is reported after 20 simulated minutes.
- It does not check the parts you grip, or anything that is not in the **Cell** tab.

**Arm speed** on the right sets how fast the whole arm may move, from 1x to 8x. Not every joint goes up to 8x. See the [README](README.md#speed).

**Finding a mistake:**

1. Press **Check** and look for the block with the red frame.
2. Set a breakpoint before the place that goes wrong.
3. Press **Run**, then **Step** through the next blocks.
4. Watch the variables under **Signals and variables**.

The bottom panel also has charts of the **joint angles** and the **tool speed**. Point at a chart to read older values. **Listing** shows all programs as text.

## 9. The cell: parts, obstacles, bases and tools

The **Cell** tab describes what stands around the arm.

| Item | Meaning |
|---|---|
| **Part** | Can be gripped. The arm is not checked against it |
| **Obstacle** | Must not be touched. The program stops before the arm hits it |
| **Base** | See [Base](#base-shift-the-work-area) |
| **Tool** | See [Tool](#tool-longer-gripper) |

**Centre** is the middle of the box and **Size** its full size. A cube of 30 mm that stands on the table has its centre at Z 15.

**Reset parts** puts moved parts back. If you rename or delete a base or tool, also change the blocks that use it.

The app knows only what you enter here. It does not see your real table.

## 10. Setup

| Setting | Meaning |
|---|---|
| Project | Name of the project, used as the file name |
| Offset | Corrects a joint that does not stand straight at 90° |
| Reversed | For a joint that turns the wrong way |
| Min, Max | Range in which a joint may move |
| °/s, °/s² | Top speed and acceleration of each joint. **Arm speed** sets them for you |
| Dimensions | Lengths of the arm |
| Fingertip clearance to table | How far the fingertips stay above the table |
| Show reachable area | Marks the places the fingertips can reach at the current height and tilt |
| Show tool path | Shows the yellow line |

Demos keep all these values. **New project** and **Open…** keep only the calibration, which is Offset, Reversed, Min and Max.

### Calibrate the servos

No two arms are put together exactly alike. The calibration finds out where each joint is really straight and how far it can move.

The servos report neither their position nor their load. The app therefore cannot feel an end stop. You watch and listen, and the app measures.

1. Read [Using the real arm](#11-using-the-real-arm) and go live. Without a live arm you can only practise.
2. Open **Setup** and press **Calibrate…**. The window leads you through 17 steps, one at a time.
3. If the arm is not upright, press **Move upright** and wait.
4. Hold **−** or **+** as the step says. Use **Fine** for the last degrees.
5. Press the green button to mark the place. The window confirms it and goes on to the next step.
6. After the last step, check the new values and press **Save calibration**.
7. Press **Move upright** once more. The arm should now stand exactly straight.

| Joint | Straight | Lowest and Highest |
|---|---|---|
| Base | Seen from above, the arm faces exactly forward | Turned as far as it goes to each side. Watch the cables |
| Shoulder | Seen from the side, the lower part of the arm is vertical | The whole arm leans over to each side. Keep 50 cm clear all around |
| Elbow | Seen from the side, both parts of the arm are in one line | Bent to each side |
| Wrist pitch | Seen from the side, the gripper is in line with the arm | Bent to each side |
| Wrist roll | Seen from the front, the gripper is not twisted | Turned to each side |
| Gripper | Not needed | Lowest is wide open, Highest is just closed |

**Let go just before a joint touches something. If a servo buzzes or stops moving, move it back at once.** A blocked servo overheats, and the fuse on the shield may cut the power, which drops the arm.

- The joint moves only while you hold the button, at 8°/s or at 2°/s with **Fine**. **Move upright** moves at 15°/s at most.
- The search ends at the limits of the firmware: 15° to 165° for the shoulder, 10° to 73° for the gripper and 0° to 180° for the others. The window tells you when a joint is there. If the servo is quiet, mark that place.
- Obstacles from the **Cell** tab and the table still stop the arm. Remove obstacles that are not really there.
- The app stays 2° away from every other end you mark.
- You need not do everything. **Skip** leaves a value as it is, **Finish…** goes straight to saving, and a click in the table opens any step.
- After **STOP** your marks are still there when you go live and open the window again. Closing the app discards marks you have not saved.
- Afterwards, check points you taught before. The real arm now stands a little differently there.

The app remembers the calibration and uses it for every project. If you have never calibrated, a project you open brings its own. **Export** saves it as a file, for example as a backup or for another computer, and **Import…** loads it. **Reset** returns to the standard values.

## 11. Using the real arm

**Read [Safety](README.md#safety) first.** The arm can move suddenly, and it drops when it loses power.

You need the [firmware](README.md#installing-the-firmware) on the board.

1. Try the program in simulation until **Check** passes.
2. Press **Connect**.
3. Press **Power on…** and follow the instructions. The arm must stand as the 3D view shows. After about three seconds the app goes live.
4. Leave **T1 slow** selected, set **Arm speed** to 1x, and keep your hand near the power plug.
5. Press **Run**.
6. If everything is right, choose **Automatic** and raise the speed step by step.
7. When you are done, press **Power off…**, hold the arm and confirm.

| Control | What it does |
|---|---|
| **Go live** | The real arm follows the simulation from now on. The simulation first takes over the arm's pose, so nothing jumps |
| **Leave live mode** | The arm holds its pose, and the simulation moves on its own |
| **T1 slow** | Programs run at 30 % at most |
| **Automatic** | Programs run at full arm speed |
| **Disconnect** | The arm keeps its power and holds its pose |

The arm has no position sensors. The app shows the angles it has sent, not where the arm really is.

All demos and examples have been run on a real arm. Yours may differ in calibration, load and surroundings, so still check each program yourself.

**Before you run an example on the real arm:**

- Clear the space the arm moves through. The 3D view shows the path.
- Put real objects where the **Cell** tab lists them, one side facing the arm. The simulation does not notice a missing cube.
- Real objects differ a little. Correct the points with **Go**, jogging and **Update**.
- Adjust the closing angle of the gripper to the object.

The [Xbox controller](README.md#xbox-controller) can jog the arm, teach points and start programs. In live mode, hold LB to move the arm.

## 12. Files, undo and keys

- The app saves your project by itself and opens it again at the next start.
- **Save project** writes a `.json` file, and **Open…** loads one. Save every project you want to keep: the automatic copy holds only the latest one.
- **Export program listing** writes all programs as text.
- **Undo** also brings back the project you had before **New project**, **Open…** or a demo. It forgets everything when the app closes.

| Key | Action |
|---|---|
| Esc | **STOP** |
| F5 | Run or continue |
| F6 | Pause |
| F10 | Step |
| Delete | Delete the selected block |
| Ctrl+Z | Undo |
| Ctrl+Y or Ctrl+Shift+Z | Redo |

## 13. Messages and what to do

After a fault, press **Acknowledge** or simply **Run** again. The program then starts from the beginning.

| Message | What to do |
|---|---|
| … it needs the gripper from … to … | The demo or example does not fit the gripper limits or offset in **Setup**. Widen the range only if your gripper can really move that far |
| … the offset is …, but at most 30° is possible | The horn sits too far round on the servo. Take the arm's power away, refit the horn, and calibrate again |
| … the range from … to … must contain … | **Lowest** and **Highest** must lie on both sides of the upright pose. Mark them again |
| Not marked: the joint is still near the start | Move the joint to its end first, then press the green button |
| … is not reachable | The place is too near, too far or outside a joint limit. Change the position or the tilt |
| path is … at 40 % | Both ends are fine, but the straight way is not. Use PTP, or a point in between |
| path crosses a singularity | The line passes too close to the base axis. Use PTP or another tilt |
| … would exceed its limit | A joint would leave its range. Teach the point again, or check **Min** and **Max** |
| the three CIRC points lie on a line | Move the via point to the side |
| fingertips too close to the table | Raise the target, or check the tool length |
| … would hit … | Go around the obstacle, for example with a higher point |
| gripper would hit the upper arm | The arm is folded too tightly. Use a place further out |
| unknown variable 'n' | Give it a value with **Set** first, and check upper and lower case |
| incomplete expression, unexpected text | Check the calculation. Decimals need a point |
| no point, no program, no base, no tool | The block uses a name that no longer exists. Choose another one |
| too many nested program calls | A program calls itself. Choose another one in **Call** |
| still running after 20 minutes | **Check** found a loop that does not end, or that waits for an input |
| Jog blocked | The arm is at a limit or too close to something. Move the other way |
| Leave live mode before opening a file | Another project or calibration could move the arm. Press **Leave live mode** first |
| Paused: the arm lags behind | The real arm cannot keep up. Lower the speed or the load |
