@tool
class_name PhysicsCharacterBody3D
extends RigidBody3D
## A class that combines CharacterBody3D and RigidBody3D. velocity is directly set, 
## while the body still interacts nicely with other physics objects.

@export_group("Movement")
## Maximum angle in radians where a slope is still considered a floor (or a ceiling), rather than a wall.
@export_range(0, 360, 0.1, "radians_as_degrees")
var floor_max_angle: float = PI/4
## Whether to snap to the floor when within floor snap range.
@export
var floor_snap: bool = true:
	set(value):
		floor_snap = value
		notify_property_list_changed()
## The length in metres where the character will snap to the floor when walking over uneven terrain.
@export_range(0, 1.0, 0.05, "suffix:m")
var floor_snap_length: float = 0.1
@export_group("Physics")
## Whether this body can be pushed by other rigid bodies.
@export
var can_be_pushed: bool = true
## Whether this body can push others.
@export
var can_push: bool = true

## The requested velocity of the body.
var velocity: Vector3

var _is_on_floor: bool = false
var _is_on_wall: bool = false
var _is_on_ceiling: bool = false

var _floor_velocity: Vector3 = Vector3.ZERO
var _wall_velocity: Vector3 = Vector3.ZERO

var _floor_normal: Vector3 = Vector3.ZERO

## Emitted at the start of the '_integrate_forces' callback.
signal started_integrating_forces
## Emitted at the end of the '_integrate_forces' callback.
signal finished_integrating_forces


## Whether the body is on a floor.
func is_on_floor() -> bool:
	return _is_on_floor


## Whether the body is on a ceiling.
func is_on_ceiling() -> bool:
	return _is_on_ceiling


## Whether the body is on a wall.
func is_on_wall() -> bool:
	return _is_on_wall


## Whether the body is on a wall, but not a floor or ceiling.
func is_on_wall_only() -> bool:
	return _is_on_wall and not _is_on_floor and not _is_on_ceiling


## Get the real velocity of the rigid body this body represents in m/s.
func get_real_velocity() -> Vector3:
	return linear_velocity


## Get the relative velocity w.r.t. the floor.
func get_relative_velocity() -> Vector3:
	return linear_velocity - _floor_velocity


## Get the velocity of the ground the character is currently on in m/s.
func get_floor_velocity() -> Vector3:
	return _floor_velocity


## Get the average velocity of the walls the character is touching in m/s.
func get_wall_velocity() -> Vector3:
	return _wall_velocity


## The normal of the floor. If there's no floor, will return the zero vector.
func get_floor_normal() -> Vector3:
	return _floor_normal


## Snap the body to the floor if they are within floor snap range.
func apply_floor_snap(snap_length: float = floor_snap_length) -> bool:
	if is_zero_approx(snap_length):
		return false
	var margin: float = 0.001
	var max_collisions: int = 4
	var movement: Vector3 = Vector3.DOWN * max(margin, snap_length)
	var collision: KinematicCollision3D = move_and_collide(movement, true, margin, true, max_collisions)
	if not collision:
		return false
	if collision.get_angle() < floor_max_angle:
		if collision.get_travel().length() > margin:
			global_position += Vector3.UP * (Vector3.UP.dot(collision.get_travel()))
		return true
	return false


## Calculates and sets the rigid body linear velocity taking into account currently colliding bodies.
func update_velocity(state: PhysicsDirectBodyState3D = PhysicsServer3D.body_get_direct_state(get_rid())) -> void:
	## Reset members
	_is_on_floor = false
	_is_on_wall = false
	_is_on_ceiling = false
	
	## Define contacts
	var contacts: Array[Contact]
	for index in range(state.get_contact_count()):
		contacts.append(Contact.new(self, state, index))
	
	## Adjust contact velocities based on resistance through mass
	for contact in contacts:
		if contact.normal.dot(contact.velocity) <= 0:
			continue
		if not can_be_pushed:
			contact.velocity = contact.velocity.slide(-contact.normal)
		elif contact.object is RigidBody3D:
			var velocity_change: Vector3 = contact.impulse / mass
			contact.velocity = contact.velocity.limit_length(velocity_change.length())
	
	## Determine floor and wall velocity
	_floor_velocity = Vector3.ZERO
	_wall_velocity = Vector3.ZERO
	_floor_normal = Vector3.ZERO
	var floor_contacts: int = 0
	var wall_contacts: int = 0
	for contact in contacts:
		if contact.type == Contact.Type.FLOOR:
			_is_on_floor = true
			floor_contacts += 1
			_floor_velocity += contact.velocity
			_floor_normal += contact.normal
		if contact.type == Contact.Type.WALL:
			_is_on_wall = true
			wall_contacts += 1
			_wall_velocity += contact.velocity
		if contact.type == Contact.Type.CEILING:
			_is_on_ceiling = true
	
	_floor_velocity = _floor_velocity / floor_contacts if floor_contacts > 0 else Vector3.ZERO
	_wall_velocity = _wall_velocity / wall_contacts if wall_contacts > 0 else Vector3.ZERO 
	_floor_normal = (_floor_normal / floor_contacts).normalized() if floor_contacts > 0 else Vector3.ZERO
	
	## Determine linear velocity
	var new_velocity: Vector3 = velocity + _floor_velocity.slide(Vector3.UP)
	for contact in contacts:
		## Define relative velocities
		var relative_velocity: Vector3 = new_velocity - contact.velocity
		var horizontal_relative_velocity: Vector3 = relative_velocity.slide(Vector3.UP)
		
		## Define how we are moving relative to contact
		var contact_dot_product: float = relative_velocity.dot(contact.normal)
		var up_dot_product: float = relative_velocity.dot(Vector3.UP)
		var is_moving_towards_contact: bool = not is_zero_approx(contact_dot_product) and contact_dot_product < 0
		var is_moving_upwards: bool = not is_zero_approx(up_dot_product) and up_dot_product > 0
		
		## Slide velocity against contact
		var floor_is_sloped: bool = not contact.normal.is_equal_approx(Vector3.UP)
		if contact.type == Contact.Type.FLOOR and floor_is_sloped and ((is_moving_upwards and is_moving_towards_contact) or not is_moving_upwards):
			var slope_tangent: Vector3 = contact.normal.cross(Vector3.UP).normalized().rotated(contact.normal, -PI/2)
			var slope_across: Vector3 = contact.normal.cross(Vector3.UP).normalized()
			var slope_basis: Basis = Basis(slope_across, contact.normal, slope_tangent)
			var rotation_basis: Basis = Basis.IDENTITY.rotated(Vector3.UP, slope_across.signed_angle_to(Vector3.RIGHT, Vector3.DOWN))
			var basis_scale: float = cos(contact.angle)
			var scaled_slope_basis: Basis = slope_basis.scaled_local(Vector3(1.0, basis_scale, basis_scale))
			relative_velocity = horizontal_relative_velocity * rotation_basis * scaled_slope_basis.inverse() ## It came to me in a dream
		elif is_moving_towards_contact:
			relative_velocity = relative_velocity.slide(contact.normal)
		
		## Prevent crawling up walls
		if contact.type == Contact.Type.WALL:
			var gained_vertical_velocity: float = (relative_velocity + contact.velocity).y - new_velocity.y
			relative_velocity.y -= gained_vertical_velocity
		
		## Prevent sideways sliding on ceiling
		if contact.type == Contact.Type.CEILING:
			var gained_horizontal_velocity: Vector3 = (relative_velocity + contact.velocity) - new_velocity
			gained_horizontal_velocity.y = 0
			relative_velocity -= gained_horizontal_velocity
		
		## Recompose velocity
		new_velocity = relative_velocity + contact.velocity
	
	linear_velocity = new_velocity
	angular_velocity = Vector3.ZERO


func _ready() -> void:
	_setup()
	if max_contacts_reported <= 0:
		push_warning("max contacts reported must be greater than zero.")


func _init() -> void:
	_setup()


func _validate_property(property: Dictionary) -> void:
	## conditional property
	if property.name == "floor_snap_length" and not floor_snap:
		property.usage = PROPERTY_USAGE_NO_EDITOR
	
	## Hide unused properties
	if property.name == "gravity_scale":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "center_of_mass_mode":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "inertia":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "sleeping":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "can_sleep":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "lock_rotation":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "freeze":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "freeze_mode":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "custom_integrator":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "continuous_cd":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "contact_monitor":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "linear_velocity":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "linear_damp_mode":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "linear_damp":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "angular_velocity":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "angular_damp_mode":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "angular_damp":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "constant_force":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "axis_lock_angular_x":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "axis_lock_angular_y":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "axis_lock_angular_z":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "constant_torque":
		property.usage = PROPERTY_USAGE_NO_EDITOR
	if property.name == "max_contacts_reported":
		property.usage = PROPERTY_USAGE_NO_EDITOR


func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	if Engine.is_editor_hint():
		return
	started_integrating_forces.emit()
	var was_on_floor: bool = is_on_floor()
	update_velocity(state)
	_apply_forces(state)
	if floor_snap and was_on_floor and not is_on_floor():
		_is_on_floor = apply_floor_snap()
	finished_integrating_forces.emit()


func _apply_forces(state: PhysicsDirectBodyState3D) -> void:
	if not can_push:
		return
	for index in range(state.get_contact_count()):
		var contact: Contact = Contact.new(self, state, index)
		if contact.object is not RigidBody3D:
			continue
		
		## Apply contact impulse
		contact.object.apply_impulse(-contact.impulse, contact.position - contact.object.global_position)


func _setup() -> void:
	can_sleep = false
	custom_integrator = true
	continuous_cd = true
	contact_monitor = true
	axis_lock_angular_x = true
	axis_lock_angular_z = true
	axis_lock_angular_y = false
	max_contacts_reported = 16 ## based of CharacterBody3D's source code

class Contact:
	enum Type
	{
		FLOOR,
		WALL,
		CEILING
	}
	
	var position: Vector3
	var velocity: Vector3
	var angular_velocity: Vector3
	var normal: Vector3
	var angle: float
	var impulse: Vector3
	var object: PhysicsBody3D
	var type: Type = Type.FLOOR
	
	func _init(character_body: PhysicsCharacterBody3D, state: PhysicsDirectBodyState3D, index: int) -> void:
		position = state.get_contact_local_position(index)
		normal = state.get_contact_local_normal(index)
		angle = acos(normal.dot(Vector3.UP))
		impulse = state.get_contact_impulse(index)
		object = state.get_contact_collider_object(index) as PhysicsBody3D
		velocity = Vector3.ZERO
		if object:
			var contact_state: PhysicsDirectBodyState3D = PhysicsServer3D.body_get_direct_state(object.get_rid())
			velocity = contact_state.get_velocity_at_local_position(position - object.global_position)
			angular_velocity = contact_state.angular_velocity
		if angle < character_body.floor_max_angle:
			type = Type.FLOOR
		elif angle >= character_body.floor_max_angle and angle <= PI - character_body.floor_max_angle:
			type = Type.WALL
		else:
			type = Type.CEILING
