"""Run the existing VocoType recognizer in its own Python environment."""
import base64
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys
import tempfile
import wave

sys.path.insert(0, str(Path.cwd()))
protocol = sys.stdout


def send(result):
    protocol.write("AXIS_ASR " + json.dumps(result, ensure_ascii=False) + "\n")
    protocol.flush()


def main():
    from app.funasr_server import FunASRServer

    server = FunASRServer()
    result = server.initialize()
    send(result)
    if not result.get("success"):
        return
    with tempfile.TemporaryDirectory(prefix="axishub-asr-") as folder:
        audio = Path(folder) / "recording.wav"
        for request in sys.stdin:
            try:
                pcm = base64.b64decode(request.rstrip(), validate=True)
                with wave.open(str(audio), "wb") as wav:
                    wav.setparams((1, 2, 16000, 0, "NONE", "not compressed"))
                    wav.writeframes(pcm)
                result = server.transcribe_audio(str(audio))
                text = result.get("text", "").strip()
                if result.get("success"):
                    result = {"success": True, "text": "" if text == "[]" else text}
                send(result)
            except Exception as error:
                send({"success": False, "error": str(error)})
            finally:
                audio.unlink(missing_ok=True)


if __name__ == "__main__":
    with redirect_stdout(sys.stderr):
        try:
            main()
        except Exception as error:
            send({"success": False, "error": str(error)})
