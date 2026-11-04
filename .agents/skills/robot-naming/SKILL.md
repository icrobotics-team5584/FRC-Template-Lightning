---
name: robot-naming
description: Apply robot type and function naming conventions when introducing, renaming, or reviewing names.
---

## Naming

### Naming type relationships
A type name must match the relationship the code actually has. If the name
implies an is-a or has-a that the types do not have, the name is wrong, however
natural it reads.
A base class or interface is named after the thing every subclass **is**.
`TalonFXMotor : Motor` reads true: a TalonFX motor is a motor.

### Naming functions
Almost always use a verb: elevator.MoveUp() is better than elevator.Up().
GetValue() is better than Value().
If getting the result requires some work, indicate that by using "Make", "Calculaute" or similar.
The exception is boolean functions, these can often be worded as questions: IsElevating() is better than "CheckIfElevating()"
