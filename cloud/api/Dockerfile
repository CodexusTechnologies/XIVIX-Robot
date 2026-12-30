FROM python:3.12-slim
WORKDIR /srv
COPY cloud/api/requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY cloud/api/xivix_api xivix_api
COPY ai/maintenance/model.py maintenance/model.py
RUN touch maintenance/__init__.py && useradd -r xivix && mkdir -p /data/firmware && chown xivix /data/firmware
USER xivix
EXPOSE 8000
CMD ["uvicorn", "xivix_api.main:app", "--host", "0.0.0.0", "--port", "8000", "--proxy-headers"]
