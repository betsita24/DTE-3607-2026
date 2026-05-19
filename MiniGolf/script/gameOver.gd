extends Control

var shots = 0

onready var label = $Label2

func _ready():
	label.text =  str(shots)
