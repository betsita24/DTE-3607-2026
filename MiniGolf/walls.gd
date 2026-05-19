extends Spatial

func _ready():
	for wall in get_children():
		if wall is StaticBody:
			wall.physics_material_override = PhysicsMaterial.new()
			wall.physics_material_override.friction = 0.16
