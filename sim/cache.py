old controller with distance data from encoders
def error():
    x = d.sensordata[3] + d.sensordata[4]
    return x

def error_rate():
    dx = d.sensordata[5] + d.sensordata[6]
    return dx
