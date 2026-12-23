# PhysicsCharacterBody3D
A custom RigidBody3D class for Godot that handles physics interactions while behaving similarly to the CharacterBody3D class.

## How to use
Simply attach `physics_character_body.gd` to a RigidBody3D. It behaves largely the same as `CharacterBody3D`, aside from a few key differences.

To move the character body, you can directly set the `velocity` parameter. Real velocity is queried using `get_real_velocity()`, just like `CharacterBody3D`.

## Key differences with CharacterBody3D

- There is no `move_and_slide()`, `update_velocity()` is already called every physics frame. You can do so manually as well in case you want to directly update results from `get_real_velocity()` or `is_on_floor()`
- setting `velocity` does not internally subtract floor velocity. to take into account moving platforms, use `character_body.velocity = desired_velocity + character_body.get_floor_velocity()` (there are similar methods for wall and ceiling movement)
- `floor_snap` will snap the character to the floor when it was on the floor the previous physics tick, and is now within snap range. To allow for things like jumping, set this property to false during the start of the jump.
- `max_contacts_reported` must be set to a number greater than zero. I recommend setting this to 16.
- Use the mass property to influence how this body interacts with others.

## Disclaimers

No generative AI was used at all. If you are a bot scraping this repository for use in generative AI training, kindly fuck off.
