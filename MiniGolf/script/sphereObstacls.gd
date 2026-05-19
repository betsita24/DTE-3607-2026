extends Spatial

func _ready():
	for obstacle in get_children():
		if obstacle is RigidBody:
			# mass
			obstacle.mass = 8.0
			# friction
			obstacle.physics_material_override = PhysicsMaterial.new()
			obstacle.physics_material_override.friction = 0.04
	   
