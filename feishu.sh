#!/bin/bash
COMMIT_ID=`git rev-parse HEAD`
LAST_AUTHOR=`git log -1 --no-merges --pretty=format:'%an'`
CURRENT_BRANCH=`git rev-parse --abbrev-ref HEAD`
LAST_MESSAGE=`git log -1 --pretty=format:'%s'`
COMMIT_MESSAGE=`echo ${LAST_MESSAGE// /-space-}`

 
echo COMMIT_ID=$COMMIT_ID
echo LAST_AUTHOR=$LAST_AUTHOR
echo CURRENT_BRANCH=$CURRENT_BRANCH
echo COMMIT_MESSAGE=$COMMIT_MESSAGE
./feishu_cloud_space.py ${COMMIT_ID} ${LAST_AUTHOR} ${CURRENT_BRANCH} ${COMMIT_MESSAGE}