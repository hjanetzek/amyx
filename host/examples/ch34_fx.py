# ch34_fx.py -- run on an AMYboard with the USB expander firmware.
#
# USB OUT channels 3/4 (the 4-ch alt setting) arrive in AMY as the AUDIO_EXT0/1
# oscillators (tulip.usb_audio(ch34='amy'), the default). This sets up one
# oscillator per channel, panned L/R, through a 24 dB lowpass at 1 kHz, plus
# reverb, so host audio on 3/4 comes out of the line out processed by AMY,
# mixed with the dry OUT 1/2.
#
#   import ch34_fx; ch34_fx.start()     # or paste into the REPL
#   ch34_fx.stop()
import amy, tulip

OSCS = (100, 101)          # pick oscillators no synth uses

def start(cutoff=1000, resonance=0.7, reverb=0.5):
    tulip.usb_audio(ch34='amy')
    for osc, wave, pan in ((OSCS[0], amy.AUDIO_EXT0, 0), (OSCS[1], amy.AUDIO_EXT1, 1)):
        amy.send(osc=osc, wave=wave, pan=pan, amp=1,
                 filter_type=amy.FILTER_LPF24, filter_freq=cutoff, resonance=resonance)
        amy.send(osc=osc, vel=1)          # start the oscillator
    amy.reverb(level=reverb)

def stop():
    for osc in OSCS:
        amy.send(osc=osc, vel=0)
    amy.reverb(level=0)
