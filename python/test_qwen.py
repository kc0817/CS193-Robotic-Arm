import os
import time

import requests

URL = "https://genai.rcac.purdue.edu/api/chat/completions"
headers = {"Authorization": f"Bearer {os.environ['GENAI_API_KEY']}"}

body = {
    "model": "qwen3.8:27b",
    "messages": [
        {"role": "system", "content":
            "Turn the robot arm command into JSON with keys action, object, near. "
            "Use null for anything not mentioned. Reply with only the JSON."},
        {"role": "user", "content": "pick up the pencil next to the blue box"},
    ],
}

start = time.perf_counter()
r = requests.post(URL, headers=headers, json=body, timeout=60)
elapsed = time.perf_counter() - start

r.raise_for_status()
data = r.json()
if data is None:
    print("Got null, probably the rate limit. Wait a minute and retry.")
else:
    print(data["choices"][0]["message"]["content"])
print(f"{elapsed:.2f} seconds")