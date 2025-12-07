import asyncio
from array import array
from machine import Pin, ADC

button_State = False
# define a coroutine with the async keyword
async def blink(led, period_ms=500):
    while True:
        # on;y blinks when the button is pressed
        if not button_State:
            led.value(0 if led.value() else 1)
        else:
            led.value(1) # kepp the LED on when button pressed
        
        # async functions MUST call await to give other tasks a chance to run!
        # this is a non-blocking sleep
        # the function you await must also be an async function
        await asyncio.sleep_ms(period_ms)

async def read_botton(btn):
    while True:
        button_State = btn.value()
        await asyncio.sleep_ms(50)



leds = [Pin(6, Pin.OUT), Pin(26, Pin.OUT), Pin(27, Pin.OUT)]
btn = Pin(20, Pin.in, Pin.PULL_DOWN)

async def main():
    # asyncio manages an event loop, which is a list of tasks to run
    loop = asyncio.get_event_loop()

    # create a task for each led
    loop.create_task(blink(leds[0], 50))
    loop.create_task(blink(leds[1], 333))
    loop.create_task(blink(leds[2], 15))
    loop.create_task(read_botton(btn))

    # wait for all tasks to finish (never)
    loop.run_forever()

# run the main event loop
asyncio.run(main())
