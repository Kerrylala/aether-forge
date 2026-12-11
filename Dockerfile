FROM node:24-alpine

WORKDIR /app
COPY package.json ./
COPY core ./core
COPY public ./public
COPY server ./server
COPY cli.mjs ./

ENV NODE_ENV=production
ENV HOST=0.0.0.0
ENV PORT=4580

EXPOSE 4580
CMD ["node", "server/app.mjs"]
