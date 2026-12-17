FROM baewooyeol/gello@sha256:5f06d7ddb6e741c6e9ec76cd3d2bd9af7f5312a4783b9915214bb257c65d367f

WORKDIR /opt/gello-jenga
COPY jenga.py leader.py viewer.py paper_cups.py scene.xml ./
COPY models/ ./models/
RUN /root/gello_software/.venv/bin/python jenga.py --demo --headless --steps 100 && \
    /root/gello_software/.venv/bin/python jenga.py --task cups --demo --headless --steps 100

ENTRYPOINT ["/usr/bin/tini", "--", "/root/gello_software/.venv/bin/python", "/opt/gello-jenga/jenga.py"]
