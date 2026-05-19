extends Spatial
onready var golfBall = $golfBall
onready var hole = $Hole
onready var cameraTarget = $cameraTarget
onready var ground = $Floor
signal golfBallMoves
const START_POSITION = Vector3(-16, 1.001, -10)
const HIT_POWER = 0.4
const MIN_DRAG = 10
const MAX_SPEED = 30
onready var obstacles = $sphereObstacles.get_children()
var obstacle_start_positions = []
var drag_start = Vector2.ZERO
var shots = 0
var finished = false
var prev_pos = START_POSITION
func _ready():
	golfBall.translation = START_POSITION
	golfBall.mass = 10.0
	var ball_mat = PhysicsMaterial.new()
	ball_mat.friction = 1e-30
	golfBall.physics_material_override = ball_mat
	var floor_mat = PhysicsMaterial.new()
	floor_mat.friction = 1e-30
	ground.physics_material_override = floor_mat
	hole.connect("body_entered", self, "_on_body_entered")
	for obstacle in obstacles:
		obstacle_start_positions.append(obstacle.translation)
func _input(event):
	if finished:
		return
	if event is InputEventMouseButton and event.button_index == BUTTON_LEFT:
		if event.pressed:
			drag_start = event.position
		else:
			hit_ball(drag_start, event.position)
func _physics_process(_delta):
	var desired_pos = golfBall.translation + Vector3(-10, 15, 8)
	desired_pos.x = clamp(desired_pos.x, -30, 5)
	desired_pos.z = clamp(desired_pos.z, -7, 7)
	cameraTarget.translation = cameraTarget.translation.linear_interpolate(desired_pos, 0.05)
	var tr = PhysicsServer.body_get_state(
		golfBall.get_rid(),
		PhysicsServer.BODY_STATE_TRANSFORM
	)
	golfBall.global_transform = tr
	if not finished:
		var ball_pos = golfBall.translation
		var hole_pos = hole.translation
		var dist = Vector2(ball_pos.x - hole_pos.x, ball_pos.z - hole_pos.z).length()
		print("ball: ", ball_pos, " hole: ", hole_pos, " dist: ", dist)
		if dist < 2:
			print("HOLE IN ONE!")
			_on_ball_in_hole()
	
func hit_ball(start_pos, end_pos):
	var drag = end_pos - start_pos
	if drag.length() < MIN_DRAG:
		return
	var direction = Vector3(-drag.y, 0, -drag.x).normalized()
	var power = min(drag.length() * HIT_POWER, MAX_SPEED)	# 3. SHOT — send velocity to backend
	golfBall.linear_velocity = direction * power
	golfBall.sleeping = false
	
	prev_pos = golfBall.translation
	shots += 1
	emit_signal("golfBallMoves")
  

func _on_ball_in_hole():
	finished = true
	golfBall.linear_velocity = Vector3.ZERO
	golfBall.sleeping = true
	golfBall.visible = false

	yield(get_tree(), "idle_frame")
	yield(get_tree(), "idle_frame")  
	
	for i in range(obstacles.size()):
		obstacles[i].translation = obstacle_start_positions[i]
		if obstacles[i] is RigidBody:
			obstacles[i].linear_velocity = Vector3.ZERO
			obstacles[i].sleeping = true

	var game_over = load("res://scenes/gameEnd.tscn").instance()
	game_over.shots = shots

	var root = get_tree().root
	var current = get_tree().current_scene

	root.add_child(game_over)
	get_tree().current_scene = game_over
	current.queue_free()
	
