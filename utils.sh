#!/usr/bin/env bash

module-from () {
    cat << EOF > ./src/main/deploy/modules/$1.json
    {
        "drive" : {
            "type" : "talonfx",
            "id" : $3,
            "canbus" : $2
        },

        "angle" : {
            "type" : "talonfx",
            "id" : $(expr $3 + 1),
            "canbus" : $2
        },

        "encoder" : {
            "type" : "cancoder",
            "id" : $(expr $3 + 2),
            "canbus" : $2
        }


    }
    EOF
}