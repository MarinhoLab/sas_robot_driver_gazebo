set -e

robot_name=$1
echo "Converting: $robot_name"

VENDOR_DIR="$HOME/.sas/sas_robot_driver_gazebo/vendor"
if [ ! -d "$VENDOR_DIR/Universal_Robots_ROS2_Description" ]; then
  echo "Download the models first: ./scripts/setup_vendor.sh ur"
  exit 1
fi

docker build -t srdg_convert --build-context repo=. docker/converter --no-cache

docker container stop extract_files || true
docker container rm extract_files || true
docker run -t -d --name extract_files srdg_convert /bin/bash
docker cp "$VENDOR_DIR/." extract_files:/root/sas/vendor/
docker exec extract_files bash -c "cd /root/sas; . convert/convert_ur.sh $robot_name"
docker cp extract_files:/root/sas/"$robot_name".sdf "$robot_name".sdf
docker container stop extract_files