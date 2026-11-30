# Same as Task.msg plus a priority. Publish on /input_tasks_prioritized.
# Higher priority is allocated first; waiting tasks age so none starve.
string task_id
string start_location
string end_location
uint8 priority 0
