"""Add timed English narration to the 41 s R9/R6b evidence edit.

Only authored narration text is sent to Microsoft's online speech service via
edge-tts. Source footage and experimental records remain local and unchanged.
The derived copy labels synthesized speech and has an optional caption track.
"""
import argparse
import asyncio
import hashlib
import json
import subprocess
import textwrap
import wave

import av
import edge_tts
import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw

from verify_cleanup import local
from visual_movie import font

OUT = 'out/r6b_r9_review_20261028'
VOICE = 'en-US-AndrewMultilingualNeural'
SAMPLE_RATE = 48000
DURATION = 41.0
SEGMENTS = [
    (0.18, 5.80, 'R nine recovers repeatedly, with the overhead safety string confirmed slack.'),
    (6.18, 13.80, 'This eight-second quiet interval reaches only one point eight five degrees of tilt. No gimbal saturation was recorded.'),
    (14.18, 20.80, 'Both runs used the same attitude gains. These hand disturbances were unmeasured and unequal.'),
    (21.18, 31.80, 'R six B rebounds to thirty-eight degrees. R nine rebounds to about ten. R six B crosses upright faster, with longer ring-command saturation.'),
    (32.18, 40.80, 'The throttle curve changed. R six B overshot before thrust reduction. Unknown forces leave the cause and coupling unresolved.'),
]


def output(name):
    return local(f'{OUT}/{name}')


def ffmpeg(*args, capture=False):
    return subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-hide_banner',
                           '-loglevel', 'error', *map(str, args)],
                          check=True, capture_output=capture)


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False) + '\n',
                    encoding='utf-8', newline='\n')


def write_wav(path, samples):
    pcm = np.rint(np.clip(samples, -1, 1) * 32767).astype('<i2')
    with wave.open(str(path), 'wb') as audio:
        audio.setnchannels(1)
        audio.setsampwidth(2)
        audio.setframerate(SAMPLE_RATE)
        audio.writeframes(pcm.tobytes())


async def synthesize(index, text, voice, regenerate):
    audio = output(f'narration/segment_{index:02}.mp3')
    metadata = output(f'narration/segment_{index:02}.json')
    identity = {'voice': voice, 'text': text, 'rate': '+0%',
                'boundary': 'SentenceBoundary', 'edge_tts': edge_tts.__version__}
    if not regenerate and audio.exists() and metadata.exists():
        saved = json.loads(metadata.read_text(encoding='utf-8'))
        if saved['request'] == identity:
            return audio, saved['boundaries']
    chunks, boundaries = [], []
    request = edge_tts.Communicate(text, voice, boundary='SentenceBoundary')
    async for chunk in request.stream():
        if chunk['type'] == 'audio':
            chunks.append(chunk['data'])
        elif chunk['type'] == 'SentenceBoundary':
            boundaries.append(chunk)
    if not chunks or not boundaries:
        raise ValueError(f'Missing speech or boundary data for segment {index}')
    audio.write_bytes(b''.join(chunks))
    write_json(metadata, {'request': identity, 'boundaries': boundaries})
    return audio, boundaries


def seconds(stamp):
    milliseconds = round(stamp * 1000)
    return (f'{milliseconds // 3600000:02}:'
            f'{milliseconds // 60000 % 60:02}:'
            f'{milliseconds // 1000 % 60:02},{milliseconds % 1000:03}')


async def build(voice, regenerate):
    output('narration').mkdir(exist_ok=True)
    source = output('R9_and_R6b_review.mp4')
    source_hash = hashlib.sha256(source.read_bytes()).hexdigest()
    timeline = np.zeros(round(DURATION * SAMPLE_RATE), dtype=np.float32)
    cues, records = [], []
    for index, (start, end, text) in enumerate(SEGMENTS):
        path, boundaries = await synthesize(index, text, voice, regenerate)
        decoded = ffmpeg('-i', path, '-f', 'f32le', '-ac', '1', '-ar', SAMPLE_RATE,
                         'pipe:1', capture=True)
        raw = np.frombuffer(decoded.stdout, dtype='<f4').copy()
        audible = np.flatnonzero(np.abs(raw) > .0004)
        if not len(audible):
            raise ValueError('Silent synthesized segment')
        first = max(0, int(audible[0]) - round(.035 * SAMPLE_RATE))
        last = min(len(raw), int(audible[-1]) + round(.13 * SAMPLE_RATE))
        trimmed = raw[first:last]
        raw_duration = len(trimmed) / SAMPLE_RATE
        tempo = max(1., raw_duration / (end - start))
        if tempo > 1.25:
            raise ValueError(f'Segment {index} needs an editorial trim: tempo {tempo}')
        trimmed_path = output(f'narration/segment_{index:02}_trimmed.wav')
        write_wav(trimmed_path, trimmed)
        paced = ffmpeg('-i', trimmed_path, '-af', f'atempo={tempo:.9f}',
                       '-f', 'f32le', '-ac', '1', '-ar', SAMPLE_RATE,
                       'pipe:1', capture=True)
        samples = np.frombuffer(paced.stdout, dtype='<f4')
        limit = round((end - start) * SAMPLE_RATE)
        if len(samples) > limit + round(.025 * SAMPLE_RATE):
            raise ValueError(f'Paced segment {index} overruns its slot')
        # Any discarded samples must be only the explicit trailing quiet pad.
        if len(samples) > limit:
            if np.max(np.abs(samples[limit:])) > .002:
                raise ValueError('Pacing would cut audible speech')
            samples = samples[:limit]
        at = round(start * SAMPLE_RATE)
        timeline[at:at + len(samples)] = samples
        trim_start = first / SAMPLE_RATE
        for boundary in boundaries:
            cue_start = start + (boundary['offset'] / 1e7 - trim_start) / tempo
            cue_end = start + ((boundary['offset'] + boundary['duration']) / 1e7 - trim_start) / tempo
            cue_start = max(start, min(cue_start, end - .02))
            cue_end = max(cue_start + .01, min(cue_end, end))
            cues.append((cue_start, cue_end, boundary['text']))
        records.append({'start_s': start, 'slot_end_s': end, 'spoken_text': text,
                        'trimmed_duration_s': raw_duration, 'tempo_factor': tempo,
                        'audio_end_s': start + len(samples) / SAMPLE_RATE,
                        'original_audio_sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
        print(f'Segment {index + 1}: {raw_duration:.2f} s, tempo {tempo:.3f}', flush=True)

    raw_mix = output('narration/narration_before_loudness.wav')
    write_wav(raw_mix, timeline)
    audio_wav = output('R9_and_R6b_narration.wav')
    ffmpeg('-y', '-i', raw_mix, '-af', 'loudnorm=I=-16:TP=-1.5:LRA=9',
           '-ar', SAMPLE_RATE, '-ac', '1', '-c:a', 'pcm_s16le', audio_wav)
    audio_mp3 = output('R9_and_R6b_narration.mp3')
    ffmpeg('-y', '-i', audio_wav, '-c:a', 'libmp3lame', '-b:a', '192k', audio_mp3)
    subtitles = output('R9_and_R6b_narration.srt')
    text = ''.join(f'{i}\n{seconds(a)} --> {seconds(b)}\n'
                   + '\n'.join(textwrap.wrap(words, width=49)) + '\n\n'
                   for i, (a, b, words) in enumerate(cues, 1))
    subtitles.write_text(text, encoding='utf-8', newline='\n')
    web_subtitles = output('R9_and_R6b_narration.vtt')
    web_text = 'WEBVTT\n\n' + ''.join(
        f'{seconds(a).replace(",", ".")} --> {seconds(b).replace(",", ".")}\n'
        + '\n'.join(textwrap.wrap(words, width=49)) + '\n\n'
        for a, b, words in cues)
    web_subtitles.write_text(web_text, encoding='utf-8', newline='\n')
    footer = Image.new('RGB', (1280, 43), 'white')
    ImageDraw.Draw(footer).text((30, 10),
        'Actual team footage / synthesized English narration / original sound remains in full source clips',
        font=font(17), fill='#52677B')
    footer_path = output('narration/narrated_footer.png')
    footer.save(footer_path)
    video = output('R9_and_R6b_review_narrated.mp4')
    ffmpeg('-y', '-i', source, '-i', audio_wav, '-i', subtitles, '-i', footer_path,
           '-filter_complex', '[0:v][3:v]overlay=0:677:format=auto[v]',
           '-map', '[v]', '-map', '1:a:0', '-map', '2:s:0',
           '-c:v', 'libx264', '-preset', 'fast', '-crf', '19', '-threads', '2',
           '-pix_fmt', 'yuv420p', '-c:a', 'aac', '-b:a', '160k', '-c:s', 'mov_text',
           '-metadata:s:a:0', 'language=eng', '-metadata:s:s:0', 'language=eng',
           '-metadata:s:s:0', 'title=English narration', '-disposition:s:0', '0',
           '-t', DURATION, '-movflags', '+faststart', video)
    assert source_hash == hashlib.sha256(source.read_bytes()).hexdigest()
    with av.open(str(video)) as media:
        assert len(media.streams.audio) == 1 and len(media.streams.subtitles) == 1
    receipt = {'date_kst': '2026-10-28', 'voice': voice,
               'engine': 'Microsoft online neural speech via edge-tts',
               'edge_tts_version': edge_tts.__version__,
               'source_video': f'{OUT}/{source.name}', 'source_video_sha256': source_hash,
               'duration_s': DURATION, 'segments': records,
               'source_footage_uploaded': False, 'experimental_logs_uploaded': False,
               'transmitted_content': 'Only the authored narration text',
               'caption_timing': 'Service sentence boundaries, adjusted for endpoint trimming and tempo',
               'outputs': {p.name: {'bytes': p.stat().st_size,
                                   'sha256': hashlib.sha256(p.read_bytes()).hexdigest()}
                           for p in [video, audio_wav, audio_mp3, subtitles, web_subtitles]}}
    write_json(output('narration_manifest.json'), receipt)
    script = '# R9/R6b narration\n\nSynthesized English voice: ' + voice + '.\n\n'
    for item in records:
        script += f"{item['start_s']:.2f}-{item['slot_end_s']:.2f} s\n\n{item['spoken_text']}\n\n"
    output('narration_script.md').write_text(script, encoding='utf-8', newline='\n')
    print('Wrote narrated video, MP3/WAV, captions and timing manifest.', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--voice', default=VOICE)
    parser.add_argument('--regenerate', action='store_true')
    args = parser.parse_args()
    asyncio.run(build(args.voice, args.regenerate))
