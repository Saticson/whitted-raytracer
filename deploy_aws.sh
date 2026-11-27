#!/usr/bin/env bash
set -euo pipefail

# Deploys 1 S3 bucket, 1 IAM role, 1 security group, and 1 free-tier EC2 host.
REGION="${AWS_REGION:-$(aws configure get region || echo us-east-1)}"
ACCOUNT_ID="$(aws sts get-caller-identity --query Account --output text)"
BUCKET="saticson-whitted-models-${ACCOUNT_ID}"
ROLE_NAME="WhittedEC2S3Role"
SG_NAME="whitted-ui-sg"

aws s3api create-bucket --bucket "$BUCKET" --region "$REGION" \
  $( [ "$REGION" != "us-east-1" ] && echo "--create-bucket-configuration LocationConstraint=$REGION" ) 2>/dev/null || true
aws s3api put-public-access-block --bucket "$BUCKET" \
  --public-access-block-configuration BlockPublicAcls=true,IgnorePublicAcls=true,BlockPublicPolicy=true,RestrictPublicBuckets=true

cat > /tmp/trust.json <<'EOF'
{"Version":"2012-10-17","Statement":[{"Effect":"Allow","Principal":{"Service":"ec2.amazonaws.com"},"Action":"sts:AssumeRole"}]}
EOF
cat > /tmp/s3policy.json <<EOF
{"Version":"2012-10-17","Statement":[{"Effect":"Allow","Action":["s3:ListBucket","s3:GetObject","s3:PutObject"],"Resource":["arn:aws:s3:::${BUCKET}","arn:aws:s3:::${BUCKET}/*"]}]}
EOF

aws iam create-role --role-name "$ROLE_NAME" --assume-role-policy-document file:///tmp/trust.json 2>/dev/null || true
aws iam put-role-policy --role-name "$ROLE_NAME" --policy-name "${ROLE_NAME}Policy" --policy-document file:///tmp/s3policy.json
aws iam create-instance-profile --instance-profile-name "$ROLE_NAME" 2>/dev/null || true
aws iam add-role-to-instance-profile --instance-profile-name "$ROLE_NAME" --role-name "$ROLE_NAME" 2>/dev/null || true
sleep 10

VPC_ID="$(aws ec2 describe-vpcs --region "$REGION" --filters Name=isDefault,Values=true --query 'Vpcs[0].VpcId' --output text)"
SG_ID="$(aws ec2 describe-security-groups --region "$REGION" --filters Name=group-name,Values="$SG_NAME" Name=vpc-id,Values="$VPC_ID" --query 'SecurityGroups[0].GroupId' --output text)"
if [ "$SG_ID" = "None" ] || [ -z "$SG_ID" ]; then
  SG_ID="$(aws ec2 create-security-group --region "$REGION" --group-name "$SG_NAME" --description "Whitted UI port 5000" --vpc-id "$VPC_ID" --query GroupId --output text)"
  aws ec2 authorize-security-group-ingress --region "$REGION" --group-id "$SG_ID" --protocol tcp --port 5000 --cidr 0.0.0.0/0
fi

AMI_ID="$(aws ssm get-parameter --region "$REGION" --name /aws/service/ami-amazon-linux-latest/al2023-ami-kernel-default-x86_64 --query Parameter.Value --output text)"
ITYPE="$(aws ec2 describe-instance-type-offerings --region "$REGION" --filters Name=instance-type,Values=t2.micro --query 'InstanceTypeOfferings[0].InstanceType' --output text)"
[ "$ITYPE" = "t2.micro" ] || ITYPE="t3.micro"

cat > /tmp/userdata.sh <<EOF
#!/bin/bash
dnf install -y python3-pip
pip3 install --no-cache-dir boto3
mkdir -p /opt/whitted
curl -fsSL https://raw.githubusercontent.com/Saticson/whitted-raytracer/main/ec2_s3_server.py -o /opt/whitted/ec2_s3_server.py
curl -fsSL https://raw.githubusercontent.com/Saticson/whitted-raytracer/main/whitted_viewer.html -o /opt/whitted/whitted_viewer.html
cat > /etc/systemd/system/whitted-ui.service <<UNIT
[Unit]
Description=Whitted S3 UI Host
After=network-online.target
[Service]
Environment=S3_BUCKET=${BUCKET}
Environment=PORT=5000
ExecStart=/usr/bin/python3 /opt/whitted/ec2_s3_server.py
Restart=always
[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable --now whitted-ui
EOF

INST_ID="$(aws ec2 run-instances --region "$REGION" \
  --image-id "$AMI_ID" --instance-type "$ITYPE" \
  --security-group-ids "$SG_ID" \
  --iam-instance-profile Name="$ROLE_NAME" \
  --user-data file:///tmp/userdata.sh \
  --tag-specifications 'ResourceType=instance,Tags=[{Key=Name,Value=whitted-host}]' \
  --query 'Instances[0].InstanceId' --output text)"

echo "Waiting for $INST_ID ($ITYPE in $REGION)..."
aws ec2 wait instance-running --region "$REGION" --instance-ids "$INST_ID"
PUB_IP="$(aws ec2 describe-instances --region "$REGION" --instance-ids "$INST_ID" --query 'Reservations[0].Instances[0].PublicIpAddress' --output text)"
echo "DEPLOYED: http://${PUB_IP}:5000/  (Bucket: ${BUCKET}, Instance: ${INST_ID})"
