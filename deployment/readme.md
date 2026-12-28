# Deployment

This folder hols deployment runtime. It's a stripped down docker image deployable to any computer with docker engine.

- From the host machine, build and pish with `docker compose build --push`. Rename image name if needed for different registries.
- Copy the docker-compose.yml to the target. Modify if needed.
- Call `docker compose up`. It will automatically pull from the registry, start the container and restart upon reboots.

## Recording

`record.sh` runs `remote_recorder` from the image and stores the `.pbscan` in a Docker volume (default `msensor-recordings`, or a host directory if the value has a `/`):

```bash
./record.sh                              # record localhost:50051 until Ctrl-C
./record.sh -a 192.168.1.20:50051 -n lab # another server, named recording
./record.sh -v /mnt/ssd/recordings       # store on a mounted disk
./record.sh --list                       # list recordings in the volume
```
