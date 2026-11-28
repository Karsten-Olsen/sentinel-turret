FROM python:3.11-slim

WORKDIR /app
COPY ai_service/ ./ai_service/
RUN pip install --no-cache-dir -e "./ai_service[dev]"

CMD ["pytest", "ai_service/tests"]
