extends Label

var moves=0
func _ready():
	text = String(moves)


func _on_main_golfBallMoves():
	moves+=1
	text=String(moves)
