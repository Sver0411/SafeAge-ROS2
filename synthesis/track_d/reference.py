"""D's exact reference queue scheduler from native/reference.py."""

def schedule(queues, progress, service, v):
    return max(range(len(queues)), key=lambda i: v * progress[i] + queues[i] * service[i])
