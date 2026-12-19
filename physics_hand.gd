extends RigidBody3D
class_name PhysicsHand
## A physical hand for mobile VR (RigidBody3D driven by velocity, Gorilla Tag style).
## It follows a target (an XRController3D or a hand-tracker anchor), pushes the
## player's body off walls/floors it touches, and grabs / throws objects from
## the "grabbable" group through its GrabArea and HoldPoint.

@export var target: Node3D
@export var player_body: RigidBody3D
## Cap on the hand speed: high speeds make Android physics jitter.
@export var max_speed := 12.0
## How hard the hand pulls toward its target, and how much it damps.
@export var follow_stiffness := 26.0
@export var follow_damping := 10.0
## How fast the hand turns to the target's rotation.
@export var rotation_stiffness := 12.0
## How strong the push off a wall is when the hand is empty.
@export var push_force := 5.0
## How close a grabbable must be to be picked up.
@export var grab_distance := 0.4
## How hard a held object is pulled to the HoldPoint.
@export var hold_stiffness := 24.0
## Throw strength: the averaged hand velocity times this.
@export var throw_multiplier := 1.4

@onready var grab_area: Area3D = $GrabArea
@onready var hold_point: Marker3D = $HoldPoint

var grabbed: RigidBody3D = null
var _candidates: Array[RigidBody3D] = []
var _hand_vel: Array[Vector3] = []
const VEL_FRAMES := 4


func _ready() -> void:
	# The hand is driven by velocity, not gravity.
	gravity_scale = 0.0
	continuous_cd = true
	contact_monitor = true
	max_contacts_reported = 8
	if grab_area != null:
		grab_area.body_entered.connect(_on_grab_area_entered)
		grab_area.body_exited.connect(_on_grab_area_exited)


func _physics_process(delta: float) -> void:
	follow_target(delta)
	push_off_contacts()
	hold_grabbed()
	record_velocity()


# ---------------------------------------------------------------- 1. follow

func follow_target(delta: float) -> void:
	if target == null:
		return
	# Position: a spring toward the target, clamped for stability.
	var desired := (target.global_position - global_position) * follow_stiffness
	desired = desired.limit_length(max_speed)
	linear_velocity = linear_velocity.lerp(desired, clampf(follow_damping * delta, 0.0, 1.0))
	# Rotation: shortest way from our orientation to the target's.
	var q_err := target.global_transform.basis.get_rotation_quaternion() * global_transform.basis.get_rotation_quaternion().inverse()
	var angle := q_err.get_angle()
	var axis := q_err.get_axis()
	if angle > PI:
		angle = TAU - angle
		axis = -axis
	angular_velocity = axis * angle * rotation_stiffness


# ---------------------------------------------------------------- 2. push off walls

func push_off_contacts() -> void:
	if grabbed != null or player_body == null:
		return
	var contacts := get_contact_count()
	if contacts == 0:
		return
	# Contact normals come from the physics server in global space: pushing the
	# player opposite the surface normal moves them away from the wall/floor.
	var push := Vector3.ZERO
	for i in range(contacts):
		var n := get_contact_local_normal(i)
		if n.length_squared() > 0.0001:
			push -= n.normalized()
	if push.length_squared() > 0.0001:
		player_body.apply_central_impulse(push.normalized() * push_force)


# ---------------------------------------------------------------- 3. grab and hold

func _on_grab_area_entered(body: Node3D) -> void:
	if body is RigidBody3D and body.is_in_group("grabbable"):
		_candidates.append(body)


func _on_grab_area_exited(body: Node3D) -> void:
	_candidates.erase(body)
	if body == grabbed:
		release()


func _nearest_candidate() -> RigidBody3D:
	var best: RigidBody3D = null
	var best_d := grab_distance
	for c in _candidates:
		if not is_instance_valid(c):
			continue
		var d := hold_point.global_position.distance_to(c.global_position)
		if d < best_d:
			best_d = d
			best = c
	return best


## Public: call from the Input Map ("grab") or from tracker code.
func grab() -> void:
	if grabbed != null:
		return
	var body := _nearest_candidate()
	if body == null:
		return
	grabbed = body
	grabbed.gravity_scale = 0.0
	grabbed.angular_velocity = Vector3.ZERO


## Public: call from the Input Map ("release") or from tracker code.
func release() -> void:
	if grabbed == null:
		return
	var thrown := grabbed
	thrown.gravity_scale = 1.0
	# The averaged velocity of the last frames makes throws steady on a phone.
	thrown.apply_central_impulse(average_velocity() * thrown.mass * throw_multiplier)
	grabbed = null


func hold_grabbed() -> void:
	if grabbed == null:
		return
	if not is_instance_valid(grabbed):
		grabbed = null
		return
	# Held by velocity: it follows the HoldPoint without teleporting.
	var to_hold := hold_point.global_position - grabbed.global_position
	grabbed.linear_velocity = to_hold * hold_stiffness
	grabbed.angular_velocity = Vector3.ZERO


# ---------------------------------------------------------------- 4. throw

func record_velocity() -> void:
	_hand_vel.append(linear_velocity)
	if _hand_vel.size() > VEL_FRAMES:
		_hand_vel.pop_front()


func average_velocity() -> Vector3:
	if _hand_vel.is_empty():
		return Vector3.ZERO
	var sum := Vector3.ZERO
	for v in _hand_vel:
		sum += v
	return sum / float(_hand_vel.size())
