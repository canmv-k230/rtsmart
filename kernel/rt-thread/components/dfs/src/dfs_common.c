/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <limits.h>
#include <rthw.h>
#include <rtthread.h>

#include <dfs_common.h>

void dfs_dirent_fill(struct dirent *d, const char *name, rt_uint8_t type)
{
    rt_size_t length = rt_strlen(name);

    if (length > sizeof(d->d_name) - 1)
        length = sizeof(d->d_name) - 1;

    d->d_type = type;
    d->d_namlen = (rt_uint8_t)length;
    d->d_reclen = (rt_uint16_t)sizeof(struct dirent);
    rt_memcpy(d->d_name, name, length);
    d->d_name[length] = '\0';
}

int dfs_open_again(struct dfs_fd *file)
{
    if ((file->flags & O_CREAT) && (file->flags & (O_EXCL | O_DIRECTORY)))
        return -EEXIST;
    if (file->fnode->type == FT_DIRECTORY)
    {
        if (!(file->flags & O_DIRECTORY))
            return -ENOENT;
        if ((file->flags & O_ACCMODE) != O_RDONLY)
            return -EISDIR;
    }
    if (file->fnode->type != FT_DIRECTORY && (file->flags & O_DIRECTORY))
        return -ENOTDIR;
    file->pos = 0;

    return 0;
}

int dfs_seek_any(struct dfs_fd *file, off_t offset)
{
    if (offset < 0)
        return -EINVAL;
    if (file->fnode->fs && file->fnode->fs->ops &&
        (file->fnode->fs->ops->flags & DFS_FS_FLAG_LSEEK_POS))
    {
        __atomic_store_n(&file->pos, offset, __ATOMIC_RELAXED);
        return 0;
    }
    if (offset > INT_MAX)
        return -EOVERFLOW;
    __atomic_store_n(&file->pos, offset, __ATOMIC_RELAXED);

    return (int)offset;
}

int dfs_flush_none(struct dfs_fd *file)
{
    return 0;
}

/* tmpfs and ramfs names have up to 31 characters. */
#define NAME_LIST_NAME_MAX  (RT_NAME_MAX < 32 ? 32 : RT_NAME_MAX + 1)

struct dfs_name_list
{
    rt_uint32_t count;      /* entries of the folder, also those without room */
    rt_uint32_t room;
    struct
    {
        rt_uint8_t type;    /* DT_xxx */
        char name[NAME_LIST_NAME_MAX];
    } entry[];
};

void dfs_name_list_add(struct dfs_name_list *list, const char *name, rt_uint8_t type)
{
    if (list->count < list->room)
    {
        list->entry[list->count].type = type;
        rt_strncpy(list->entry[list->count].name, name, NAME_LIST_NAME_MAX - 1);
        list->entry[list->count].name[NAME_LIST_NAME_MAX - 1] = '\0';
    }
    list->count ++;
}

void dfs_name_list_add_objects(struct dfs_name_list *list, enum rt_object_class_type type,
                               rt_uint8_t (*d_type)(struct rt_object *object))
{
    struct rt_object_information *information = rt_object_get_information(type);
    struct rt_list_node *node;
    rt_base_t level;

    RT_ASSERT(information != RT_NULL);

    level = rt_hw_interrupt_disable();
    for (node = information->object_list.next; node != &(information->object_list); node = node->next)
    {
        struct rt_object *object = rt_list_entry(node, struct rt_object, list);
        char name[RT_NAME_MAX + 1];

        /* A name of RT_NAME_MAX characters has no end. */
        rt_strncpy(name, object->name, RT_NAME_MAX);
        name[RT_NAME_MAX] = '\0';
        dfs_name_list_add(list, name, d_type ? d_type(object) : DT_REG);
    }
    rt_hw_interrupt_enable(level);
}

void dfs_name_list_free(struct dfs_fd *file)
{
    rt_free(file->data);
    file->data = RT_NULL;
}

static struct dfs_name_list *name_list_create(struct dfs_fd *file,
                                              void (*copy)(struct dfs_fd *file, struct dfs_name_list *list))
{
    struct dfs_name_list *list = RT_NULL;
    rt_uint32_t room;

    /* More can be added while this allocates: try until all fit. */
    do
    {
        room = list ? list->count + 4 : 8;
        rt_free(list);
        list = rt_malloc(sizeof(*list) + room * sizeof(list->entry[0]));
        if (list == RT_NULL)
            return RT_NULL;
        list->room = room;
        list->count = 0;
        copy(file, list);
    }
    while (list->count > list->room);

    return list;
}

/* A folder's position counts sizeof(struct dirent) per entry, on every file
 * system: lseek()/seekdir() take a getdents d_off. */
int dfs_name_list_getdents(struct dfs_fd *file, struct dirent *dirp, uint32_t count,
                           void (*copy)(struct dfs_fd *file, struct dfs_name_list *list))
{
    struct dfs_name_list *list;
    rt_size_t start;
    rt_uint32_t index;

    count = count / sizeof(struct dirent);
    if (count == 0)
        return -EINVAL;

    /* Two threads can list through one descriptor. */
    dfs_lock();
    {
        off_t pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);

        if (pos < 0)
        {
            dfs_unlock();
            return -EINVAL;
        }
        if (file->data == RT_NULL || pos == 0)
        {
            dfs_name_list_free(file);
            file->data = name_list_create(file, copy);
            if (file->data == RT_NULL)
            {
                dfs_unlock();
                return -ENOMEM;
            }
        }
        list = (struct dfs_name_list *)file->data;

        start = (rt_size_t)pos / sizeof(struct dirent);
        for (index = 0; index < count && start + index < list->count; index ++)
            dfs_dirent_fill(&dirp[index], list->entry[start + index].name, list->entry[start + index].type);
        __atomic_store_n(&file->pos, pos + (off_t)(index * sizeof(struct dirent)), __ATOMIC_RELAXED);
    }
    dfs_unlock();

    return index * sizeof(struct dirent);
}

int dfs_memfile_resize(struct dfs_memfile *content, rt_size_t size)
{
    if (size != content->size)
    {
        rt_uint8_t *data = content->realloc(content, size);

        if (data == RT_NULL && size != 0)
            return -ENOSPC;
        content->data = data;
        content->size = size;
    }

    return 0;
}

int dfs_memfile_truncate(struct dfs_fd *file, struct dfs_memfile *content, off_t length)
{
    rt_size_t old_size = content->size;

    if (length < 0)
        return -EINVAL;
    if (dfs_memfile_resize(content, length) < 0)
        return -ENOSPC;
    if ((rt_size_t)length > old_size)
        rt_memset(content->data + old_size, 0, length - old_size);
    file->fnode->size = length;

    return 0;
}

void dfs_memfile_open(struct dfs_fd *file, struct dfs_memfile *content)
{
    if (file->fnode->type == FT_DIRECTORY)
    {
        file->pos = 0;
        return;
    }
    if ((file->flags & O_TRUNC) && (file->flags & O_ACCMODE) != O_RDONLY)
        dfs_memfile_resize(content, 0);

    file->fnode->size = content->size;
    file->pos = (file->flags & O_APPEND) ? content->size : 0;
}

int dfs_memfile_read(struct dfs_fd *file, const struct dfs_memfile *content, void *buf, size_t count)
{
    off_t pos = __atomic_load_n(&file->pos, __ATOMIC_RELAXED);

    if (pos < 0)
        return -EINVAL;
    if ((rt_size_t)pos >= content->size)
        return 0;
    if (count > content->size - (rt_size_t)pos)
        count = content->size - (rt_size_t)pos;
    if (count > (size_t)INT_MAX)
        count = (size_t)INT_MAX;

    rt_memcpy(buf, content->data + (rt_size_t)pos, count);
    __atomic_store_n(&file->pos, pos + (off_t)count, __ATOMIC_RELAXED);

    return (int)count;
}

int dfs_memfile_write(struct dfs_fd *file, struct dfs_memfile *content, const void *buf, size_t count)
{
    off_t pos;
    rt_size_t end;

    if (count == 0)
        return 0;
    if (count > (size_t)INT_MAX)
        count = (size_t)INT_MAX;

    /* O_APPEND: every write goes to the end, not only the first. */
    pos = (file->flags & O_APPEND) ? (off_t)content->size
                                   : __atomic_load_n(&file->pos, __ATOMIC_RELAXED);
    if (pos < 0)
        return -EINVAL;
    if ((rt_size_t)pos > (rt_size_t)LLONG_MAX - count ||
        (rt_size_t)pos > (rt_size_t)-1 - count)
        return -EFBIG;
    end = (rt_size_t)pos + count;

    if (end > content->size)
    {
        rt_size_t old_size = content->size;

        /* An error, not 0 bytes: stdio retries a 0-byte write forever. */
        if (dfs_memfile_resize(content, end) < 0)
            return -ENOSPC;
        /* Written past the end: the gap reads as 0. */
        if ((rt_size_t)pos > old_size)
            rt_memset(content->data + old_size, 0, (rt_size_t)pos - old_size);
    }
    file->fnode->size = content->size;

    rt_memcpy(content->data + (rt_size_t)pos, buf, count);
    __atomic_store_n(&file->pos, (off_t)end, __ATOMIC_RELAXED);

    return (int)count;
}

void dfs_stat_fill(struct stat *st, rt_uint32_t type, rt_size_t size)
{
    st->st_dev = 0;
    st->st_mode = type | S_IRUSR | S_IRGRP | S_IROTH |
                  S_IWUSR | S_IWGRP | S_IWOTH;
    if (type == S_IFDIR)
        st->st_mode |= S_IXUSR | S_IXGRP | S_IXOTH;
    st->st_size = size;
    st->st_mtime = 0;
}
