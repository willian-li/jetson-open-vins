TOPIC='/bench/ov/preview'

def check(net=('lo',),dev=(),args=(),topic=TOPIC,ipc='private'):
    if list(net)!=['lo'] or args or ipc!='private' or topic!=TOPIC:
        raise RuntimeError('isolation')
    for path in dev:
        if not path.startswith(('/dev/video','/dev/hidraw','/dev/bus/usb/')):
            raise RuntimeError('device')
